#include "stdafx.h"
#include "lv1_ufs2.h"

#include "Utilities/File.h"

#include <algorithm>
#include <ctime>
#include <list>
#include <map>
#include <vector>

LOG_CHANNEL(lv1_disk);

namespace
{
	// The volume's geometry: newfs's way of laying out UFS2 with 16 KB blocks of four 4 KB fragments. The names
	// are fs.h's.
	constexpr u64 sector_size = 512;
	constexpr u64 fsize = 4096;
	constexpr u64 bsize = 16384;
	constexpr u64 frag = bsize / fsize;
	constexpr u64 ndaddr = 12;
	constexpr u64 niaddr = 3;
	constexpr u64 nindir = bsize / 8;
	constexpr u64 inode_size = 256;
	constexpr u64 inopb = bsize / inode_size;
	constexpr u64 inodes_per_frag = fsize / inode_size;
	constexpr u64 sblock_ufs2 = 65536; // the superblock's byte offset (SBLOCK_UFS2)
	constexpr u64 sblock_size = 8192; // SBLOCKSIZE
	constexpr u64 fs_struct_size = 1376; // sizeof(struct fs)
	constexpr u64 cg_struct_size = 168; // struct cg up to cg_space
	constexpr u64 fpg = 65536; // fragments of a cylinder group
	constexpr u64 ipg = 4096; // inodes of a cylinder group
	constexpr u64 sblkno = 20; // roundup(howmany(SBLOCK_UFS2 + SBLOCKSIZE, fsize), frag)
	constexpr u64 cblkno = sblkno + 4; // + roundup(howmany(SBLOCKSIZE, fsize), frag)
	constexpr u64 iblkno = cblkno + frag;
	constexpr u64 dblkno = iblkno + ipg / inopb * frag;
	constexpr u64 rootino = 2;
	constexpr u64 dirblksiz = 512;
	constexpr u32 fs_ufs2_magic = 0x19540119;
	constexpr u32 cg_magic = 0x090255;
	constexpr u8 dt_dir = 4;
	constexpr u8 dt_reg = 8;

	static_assert(dblkno % frag == 0 && cg_struct_size + ipg / 8 + fpg / 8 <= bsize);

	// Big-endian stores into a byte buffer
	struct be_out
	{
		u8* p;

		void put8(u8 v) { *p++ = v; }
		void put16(u16 v) { write_to_ptr_unsafe<be_t<u16>>(p, v); p += 2; }
		void put32(u32 v) { write_to_ptr_unsafe<be_t<u32>>(p, v); p += 4; }
		void put64(u64 v) { write_to_ptr_unsafe<be_t<u64>>(p, v); p += 8; }
		void skip(usz n) { p += n; }
	};

	struct run
	{
		u64 frag; // first fragment
		u64 blocks; // whole blocks from there
	};

	struct node
	{
		bool directory = false;
		std::string host_path;
		u64 size = 0;
		s64 atime = 0;
		s64 mtime = 0;
		s64 ctime = 0;
		u32 nlink = 1;
		u64 parent = rootino;
		std::vector<std::pair<std::string, u64>> children; // a directory's entries, by name
		std::vector<u8> dir_data; // a directory's blocks
		u64 blocks = 0; // logical blocks
		u64 last_frags = frag; // fragments of the last block (fewer for a small file's last block)
		std::vector<run> data;
		std::vector<run> ind; // indirect blocks (see indirect_layout)
		u64 ind_count = 0;
	};

	// The indirect blocks of a file of so many blocks, numbered in this order: the single indirect block, the
	// double indirect block and its single ones, the triple indirect block, its double ones and their single ones
	struct indirect_layout
	{
		u64 single = 0; // 0 or 1
		u64 dbl_single = 0; // single indirect blocks under the double indirect block
		u64 trip_dbl = 0;
		u64 trip_single = 0;

		explicit indirect_layout(u64 blocks)
		{
			if (blocks <= ndaddr)
			{
				return;
			}

			single = 1;
			u64 rest = blocks - ndaddr - std::min(blocks - ndaddr, nindir);

			if (rest)
			{
				dbl_single = std::min((rest + nindir - 1) / nindir, nindir);
				rest -= std::min(rest, nindir * nindir);
			}

			if (rest)
			{
				trip_single = (rest + nindir - 1) / nindir;
				trip_dbl = (trip_single + nindir - 1) / nindir;
			}
		}

		bool dbl() const { return dbl_single != 0; }
		bool trip() const { return trip_single != 0; }

		u64 count() const
		{
			return single + (dbl() ? 1 + dbl_single : 0) + (trip() ? 1 + trip_dbl + trip_single : 0);
		}

		u64 dbl_root() const { return single; }
		u64 dbl_l1(u64 j) const { return single + 1 + j; }
		u64 trip_root() const { return single + (dbl() ? 1 + dbl_single : 0); }
		u64 trip_l2(u64 k) const { return trip_root() + 1 + k; }
		u64 trip_l1(u64 m) const { return trip_root() + 1 + trip_dbl + m; }
	};

	// The fragment of the n-th block of runs
	u64 block_frag(const std::vector<run>& runs, u64 n)
	{
		for (const run& r : runs)
		{
			if (n < r.blocks)
			{
				return r.frag + n * frag;
			}

			n -= r.blocks;
		}

		return 0;
	}

	// What a range of fragments belongs to
	struct owner
	{
		u64 frags;
		u64 ino;
		bool indirect;
		u64 first; // the first logical block, or the first indirect block's number
	};
}

struct lv1_ufs2_volume::impl
{
	std::vector<node> nodes; // by inode number
	u64 ncg = 0;
	u64 size = 0; // fragments
	u64 csaddr = 0;
	u64 cs_frags = 0;
	s64 time = 0;
	std::vector<u8> used; // a fragment's bit is set when it is allocated
	std::map<u64, owner> owners; // by first fragment

	// Host files kept open, the most recently used first
	std::list<std::pair<u64, fs::file>> files;

	struct cg_counts
	{
		u32 ndir = 0;
		u32 nbfree = 0;
		u32 nifree = 0;
		u32 nffree = 0;
		std::array<u32, 8> frsum{};
	};

	std::vector<cg_counts> counts;

	bool is_used(u64 f) const { return used[f / 8] >> (f % 8) & 1; }
	void set_used(u64 f) { used[f / 8] |= 1 << (f % 8); }

	u64 add_node(node&& n)
	{
		nodes.push_back(std::move(n));
		return nodes.size() - 1;
	}

	void scan(u64 dir_ino)
	{
		std::vector<fs::dir_entry> entries;

		for (auto&& entry : fs::dir(nodes[dir_ino].host_path))
		{
			if (entry.name == "." || entry.name == "..")
			{
				continue;
			}

			if (entry.name.size() > 255)
			{
				fmt::throw_exception("lv1: the name of '%s/%s' is longer than UFS2 allows", nodes[dir_ino].host_path, entry.name);
			}

			entries.push_back(entry);
		}

		std::sort(entries.begin(), entries.end(), [](const fs::dir_entry& a, const fs::dir_entry& b) { return a.name < b.name; });

		std::vector<u64> subdirs;

		for (const fs::dir_entry& entry : entries)
		{
			if (entry.is_symlink)
			{
				fmt::throw_exception("lv1: '%s/%s' is a symbolic link; making one part of the disk's file system is not implemented", nodes[dir_ino].host_path, entry.name);
			}

			node n;
			n.directory = entry.is_directory;
			n.host_path = nodes[dir_ino].host_path + "/" + entry.name;
			n.size = entry.is_directory ? 0 : entry.size;
			n.atime = entry.atime;
			n.mtime = entry.mtime;
			n.ctime = entry.ctime;
			n.nlink = entry.is_directory ? 2 : 1;
			n.parent = dir_ino;

			const u64 ino = add_node(std::move(n));
			nodes[dir_ino].children.emplace_back(entry.name, ino);

			if (entry.is_directory)
			{
				nodes[dir_ino].nlink++;
				subdirs.push_back(ino);
			}
		}

		for (u64 sub : subdirs)
		{
			scan(sub);
		}
	}

	// A directory's blocks (struct direct, in chunks of DIRBLKSIZ that no entry crosses)
	void make_directory(u64 ino)
	{
		node& d = nodes[ino];
		std::vector<std::tuple<std::string, u64, u8>> entries{{".", ino, dt_dir}, {"..", d.parent, dt_dir}};

		for (const auto& [name, child] : d.children)
		{
			entries.emplace_back(name, child, nodes[child].directory ? dt_dir : dt_reg);
		}

		std::vector<u8>& out = d.dir_data;
		usz chunk = 0; // where the current chunk starts
		usz last = 0; // the last entry of the current chunk

		// The last entry of a chunk takes the rest of it
		const auto close_chunk = [&]()
		{
			write_to_ptr_unsafe<be_t<u16>>(out.data() + last + 4, static_cast<u16>(chunk + dirblksiz - last));
			out.resize(chunk + dirblksiz);
		};

		for (const auto& [name, child, type] : entries)
		{
			const usz length = (8 + name.size() + 1 + 3) & ~usz{3};

			if (out.size() - chunk + length > dirblksiz)
			{
				close_chunk();
				chunk = out.size();
			}

			last = out.size();
			out.resize(out.size() + length);
			be_out w{out.data() + last};
			w.put32(static_cast<u32>(child));
			w.put16(static_cast<u16>(length));
			w.put8(type);
			w.put8(static_cast<u8>(name.size()));
			std::memcpy(w.p, name.data(), name.size());
		}

		close_chunk();
		d.size = out.size();
	}

	// Whole blocks from the allocation cursor, split where a cylinder group's metadata lies
	std::vector<run> allocate(u64& cursor, u64 blocks)
	{
		std::vector<run> runs;

		while (blocks)
		{
			if (cursor % fpg < dblkno)
			{
				cursor = cursor / fpg * fpg + dblkno;
			}

			const u64 room = (fpg - cursor % fpg) / frag;

			if (cursor / fpg >= ncg || !room)
			{
				fmt::throw_exception("lv1: the disk's file system ran out of room while it was being made");
			}

			const u64 take = std::min(room, blocks);
			runs.push_back({cursor, take});
			cursor += take * frag;
			blocks -= take;
		}

		return runs;
	}

	void make(const std::string& root, u64 free_bytes)
	{
		time = std::time(nullptr);

		nodes.resize(rootino);
		node r;
		r.directory = true;
		r.host_path = root;
		r.nlink = 2;
		r.parent = rootino;

		fs::stat_t st{};
		fs::get_stat(root, st);
		r.atime = st.atime;
		r.mtime = st.mtime;
		r.ctime = st.ctime;
		add_node(std::move(r));
		scan(rootino);

		u64 needed_blocks = 0;

		for (u64 ino = rootino; ino < nodes.size(); ino++)
		{
			node& n = nodes[ino];

			if (n.directory)
			{
				make_directory(ino);
			}

			n.blocks = (n.size + bsize - 1) / bsize;

			// A small file's last block is only as many fragments as its data takes
			if (n.blocks && n.blocks <= ndaddr && n.size % bsize)
			{
				n.last_frags = (n.size % bsize + fsize - 1) / fsize;
			}

			n.ind_count = indirect_layout(n.blocks).count();
			needed_blocks += n.blocks + n.ind_count;
		}

		// Cylinder groups for the inodes, the blocks and the free space
		const u64 data_frags_per_cg = fpg - dblkno;
		const u64 free_blocks = free_bytes / bsize;
		ncg = std::max((nodes.size() + ipg - 1) / ipg, ((needed_blocks + free_blocks + 1) * frag + data_frags_per_cg - 1) / data_frags_per_cg);
		cs_frags = (ncg * 16 + fsize - 1) / fsize;

		// The summary area takes a whole number of blocks at the start of the first group's data
		if ((cs_frags + frag - 1) / frag + needed_blocks + free_blocks > ncg * data_frags_per_cg / frag)
		{
			ncg++;
			cs_frags = (ncg * 16 + fsize - 1) / fsize;
		}

		size = ncg * fpg;
		used.assign((size + 7) / 8, 0);
		counts.assign(ncg, {});

		for (u64 c = 0; c < ncg; c++)
		{
			for (u64 f = 0; f < dblkno; f++)
			{
				set_used(c * fpg + f);
			}
		}

		u64 cursor = dblkno;
		const std::vector<run> cs_runs = allocate(cursor, (cs_frags + frag - 1) / frag);
		csaddr = cs_runs.at(0).frag;

		for (u64 f = 0; f < cs_frags; f++)
		{
			set_used(csaddr + f);
		}

		for (u64 ino = rootino; ino < nodes.size(); ino++)
		{
			node& n = nodes[ino];
			n.data = allocate(cursor, n.blocks);
			n.ind = allocate(cursor, n.ind_count);

			u64 lbn = 0;

			for (const run& rn : n.data)
			{
				owners.emplace(rn.frag, owner{rn.blocks * frag, ino, false, lbn});

				for (u64 b = 0; b < rn.blocks; b++, lbn++)
				{
					const u64 frags = lbn + 1 == n.blocks ? n.last_frags : frag;

					for (u64 f = 0; f < frags; f++)
					{
						set_used(rn.frag + b * frag + f);
					}
				}
			}

			u64 number = 0;

			for (const run& rn : n.ind)
			{
				owners.emplace(rn.frag, owner{rn.blocks * frag, ino, true, number});
				number += rn.blocks;

				for (u64 f = 0; f < rn.blocks * frag; f++)
				{
					set_used(rn.frag + f);
				}
			}

			if (n.directory)
			{
				counts[ino / ipg].ndir++;
			}
		}

		for (u64 c = 0; c < ncg; c++)
		{
			cg_counts& cc = counts[c];
			const u64 first_ino = c * ipg;
			const u64 last_ino = std::min<u64>(first_ino + ipg, std::max<u64>(nodes.size(), first_ino));
			cc.nifree = static_cast<u32>(ipg - (last_ino - first_ino));

			for (u64 b = c * fpg; b < (c + 1) * fpg; b += frag)
			{
				u32 free = 0;

				for (u64 f = 0; f < frag; f++)
				{
					free += !is_used(b + f);
				}

				if (free == frag)
				{
					cc.nbfree++;
					continue;
				}

				cc.nffree += free;

				// Runs of free fragments in a partly used block
				u32 length = 0;

				for (u64 f = 0; f <= frag; f++)
				{
					if (f < frag && !is_used(b + f))
					{
						length++;
					}
					else if (length)
					{
						cc.frsum[length]++;
						length = 0;
					}
				}
			}
		}

		lv1_disk.notice("The disk's file system: %u inodes, %u cylinder groups, 0x%x fragments of 4 KB", nodes.size() - rootino, ncg, size);
	}

	u64 total(u32 cg_counts::*field) const
	{
		u64 sum = 0;

		for (const cg_counts& c : counts)
		{
			sum += c.*field;
		}

		return sum;
	}

	void make_superblock(u8* out) const
	{
		be_out w{out};
		w.put32(0); // fs_firstfield
		w.put32(0); // fs_unused_1
		w.put32(sblkno);
		w.put32(cblkno);
		w.put32(iblkno);
		w.put32(dblkno);
		w.put32(0); // fs_old_cgoffset
		w.put32(0xffffffff); // fs_old_cgmask
		w.put32(0); // fs_old_time
		w.put32(0); // fs_old_size
		w.put32(0); // fs_old_dsize
		w.put32(static_cast<u32>(ncg));
		w.put32(bsize);
		w.put32(fsize);
		w.put32(frag);
		w.put32(8); // fs_minfree
		w.put32(0); // fs_old_rotdelay
		w.put32(0); // fs_old_rps
		w.put32(static_cast<u32>(~(bsize - 1))); // fs_bmask
		w.put32(static_cast<u32>(~(fsize - 1))); // fs_fmask
		w.put32(14); // fs_bshift
		w.put32(12); // fs_fshift
		w.put32(1); // fs_maxcontig
		w.put32(bsize / 4); // fs_maxbpg
		w.put32(2); // fs_fragshift
		w.put32(3); // fs_fsbtodb
		w.put32(fsize); // fs_sbsize: roundup(sizeof(struct fs), fsize)
		w.skip(8); // fs_spare1
		w.put32(nindir);
		w.put32(inopb);
		w.put32(fsize / sector_size); // fs_old_nspf
		w.put32(0); // fs_optim
		w.skip(12); // fs_old_npsect, fs_old_interleave, fs_old_trackskew
		w.put32(static_cast<u32>(time)); // fs_id
		w.put32(0);
		w.put32(0); // fs_old_csaddr
		w.put32(static_cast<u32>(cs_frags * fsize)); // fs_cssize
		w.put32(static_cast<u32>((cg_struct_size + ipg / 8 + fpg / 8 + fsize - 1) / fsize * fsize)); // fs_cgsize
		w.skip(4); // fs_spare2
		w.skip(16); // fs_old_nsect, fs_old_spc, fs_old_ncyl, fs_old_cpg
		w.put32(ipg);
		w.put32(fpg);
		w.skip(16); // fs_old_cstotal
		w.put8(0); // fs_fmod
		w.put8(1); // fs_clean
		w.put8(0); // fs_ronly
		w.put8(0); // fs_old_flags
		w.skip(468 + 32); // fs_fsmnt, fs_volname
		w.skip(8 + 4 + 4); // fs_swuid, fs_pad, fs_cgrotor
		w.skip(128); // fs_ocsp and the in-core pointers
		w.put32(0); // fs_old_cpc
		w.put32(bsize); // fs_maxbsize
		w.put64(0); // fs_unrefs
		w.skip(16 * 8); // fs_sparecon64
		w.put64(sblock_ufs2); // fs_sblockloc
		w.put64(total(&cg_counts::ndir)); // fs_cstotal
		w.put64(total(&cg_counts::nbfree));
		w.put64(total(&cg_counts::nifree));
		w.put64(total(&cg_counts::nffree));
		w.skip(4 * 8); // cs_numclusters, cs_spare
		w.put64(time); // fs_time
		w.put64(size); // fs_size
		w.put64(size - sblkno - ncg * (dblkno - sblkno) - cs_frags); // fs_dsize
		w.put64(csaddr);
		w.put64(0); // fs_pendingblocks
		w.put32(0); // fs_pendinginodes
		w.skip(20 * 4); // fs_snapinum
		w.put32(16384); // fs_avgfilesize
		w.put32(64); // fs_avgfpdir
		w.put32(0); // fs_save_cgsize
		w.put64(time); // fs_mtime
		w.put32(0); // fs_sujfree
		w.skip(23 * 4); // fs_sparecon32
		w.put32(0); // fs_flags
		w.put32(0); // fs_contigsumsize
		w.put32(120); // fs_maxsymlinklen
		w.put32(2); // fs_old_inodefmt
		w.put64((ndaddr + nindir + nindir * nindir + nindir * nindir * nindir) * bsize - 1); // fs_maxfilesize
		w.put64(bsize - 1); // fs_qbmask
		w.put64(fsize - 1); // fs_qfmask
		w.put32(0); // fs_state
		w.put32(1); // fs_old_postblformat
		w.put32(1); // fs_old_nrpos
		w.skip(8); // fs_spare5
		w.put32(fs_ufs2_magic);
		ensure(w.p == out + fs_struct_size);
	}

	// The cylinder group block of group c (struct cg, then the inode and the fragment maps)
	void make_cg(u64 c, u8* out) const
	{
		const cg_counts& cc = counts[c];
		const u32 iusedoff = cg_struct_size;
		const u32 freeoff = iusedoff + ipg / 8;

		be_out w{out};
		w.put32(0); // cg_firstfield
		w.put32(cg_magic);
		w.put32(0); // cg_old_time
		w.put32(static_cast<u32>(c));
		w.put16(0); // cg_old_ncyl
		w.put16(0); // cg_old_niblk
		w.put32(fpg); // cg_ndblk
		w.put32(cc.ndir);
		w.put32(cc.nbfree);
		w.put32(cc.nifree);
		w.put32(cc.nffree);
		w.skip(12); // cg_rotor, cg_frotor, cg_irotor

		for (u32 v : cc.frsum)
		{
			w.put32(v);
		}

		w.put32(0); // cg_old_btotoff
		w.put32(0); // cg_old_boff
		w.put32(iusedoff);
		w.put32(freeoff);
		w.put32(freeoff + fpg / 8); // cg_nextfreeoff
		w.put32(0); // cg_clustersumoff
		w.put32(0); // cg_clusteroff
		w.put32(0); // cg_nclusterblks
		w.put32(ipg); // cg_niblk
		w.put32(ipg); // cg_initediblk
		w.put32(0); // cg_unrefs
		w.skip(8); // cg_sparecon32
		w.put64(time);
		w.skip(24); // cg_sparecon64
		ensure(w.p == out + cg_struct_size);

		// Inodes in use: 0 and 1 are reserved, then the volume's
		for (u64 i = 0; i < ipg; i++)
		{
			const u64 ino = c * ipg + i;

			if (ino < nodes.size())
			{
				out[iusedoff + i / 8] |= 1 << (i % 8);
			}
		}

		// Free fragments
		for (u64 f = 0; f < fpg; f++)
		{
			if (!is_used(c * fpg + f))
			{
				out[freeoff + f / 8] |= 1 << (f % 8);
			}
		}
	}

	void make_inode(u64 ino, u8* out) const
	{
		if (ino < rootino || ino >= nodes.size())
		{
			return;
		}

		const node& n = nodes[ino];
		const indirect_layout il(n.blocks);
		const u64 data_frags = n.blocks ? (n.blocks - 1) * frag + n.last_frags : 0;

		be_out w{out};
		w.put16(n.directory ? 0040777 : 0100666); // di_mode
		w.put16(static_cast<u16>(n.nlink));
		w.put32(0); // di_uid
		w.put32(0); // di_gid
		w.put32(0); // di_blksize
		w.put64(n.size);
		w.put64((data_frags + n.ind_count * frag) * fsize / sector_size); // di_blocks
		w.put64(n.atime);
		w.put64(n.mtime);
		w.put64(n.ctime);
		w.put64(n.ctime); // di_birthtime
		w.skip(16); // the nanoseconds
		w.put32(1); // di_gen
		w.put32(0); // di_kernflags
		w.put32(0); // di_flags
		w.put32(0); // di_extsize
		w.skip(16); // di_extb

		for (u64 i = 0; i < ndaddr; i++)
		{
			w.put64(i < n.blocks ? block_frag(n.data, i) : 0);
		}

		w.put64(il.single ? block_frag(n.ind, 0) : 0);
		w.put64(il.dbl() ? block_frag(n.ind, il.dbl_root()) : 0);
		w.put64(il.trip() ? block_frag(n.ind, il.trip_root()) : 0);
	}

	// Indirect block number of a file
	void make_indirect(const node& n, u64 number, u8* out) const
	{
		const indirect_layout il(n.blocks);
		be_out w{out};

		const auto data_ptrs = [&](u64 first_lbn)
		{
			for (u64 i = 0; i < nindir; i++)
			{
				w.put64(first_lbn + i < n.blocks ? block_frag(n.data, first_lbn + i) : 0);
			}
		};

		const auto ind_ptrs = [&](auto number_of, u64 count)
		{
			for (u64 i = 0; i < nindir; i++)
			{
				w.put64(i < count ? block_frag(n.ind, number_of(i)) : 0);
			}
		};

		if (il.single && number == 0)
		{
			return data_ptrs(ndaddr);
		}

		if (il.dbl())
		{
			if (number == il.dbl_root())
			{
				return ind_ptrs([&](u64 j) { return il.dbl_l1(j); }, il.dbl_single);
			}

			if (number > il.dbl_root() && number <= il.dbl_l1(il.dbl_single - 1))
			{
				return data_ptrs(ndaddr + nindir + (number - il.dbl_l1(0)) * nindir);
			}
		}

		if (il.trip())
		{
			if (number == il.trip_root())
			{
				return ind_ptrs([&](u64 k) { return il.trip_l2(k); }, il.trip_dbl);
			}

			if (number < il.trip_l1(0))
			{
				const u64 k = number - il.trip_l2(0);
				return ind_ptrs([&](u64 i) { return il.trip_l1(k * nindir + i); }, std::min(nindir, il.trip_single - k * nindir));
			}

			return data_ptrs(ndaddr + nindir + nindir * nindir + (number - il.trip_l1(0)) * nindir);
		}
	}

	fs::file& host_file(u64 ino)
	{
		for (auto it = files.begin(); it != files.end(); ++it)
		{
			if (it->first == ino)
			{
				files.splice(files.begin(), files, it);
				return files.front().second;
			}
		}

		fs::file f(nodes[ino].host_path, fs::read + fs::write);

		if (!f)
		{
			fmt::throw_exception("lv1: '%s' of the disk's file system could not be opened (%s)", nodes[ino].host_path, fs::g_tls_error);
		}

		if (files.size() >= 16)
		{
			files.pop_back();
		}

		files.emplace_front(ino, std::move(f));
		return files.front().second;
	}

	// The data fragment of a file: its bytes, past the file's end zeroes. Returns false for a fragment that
	// is not the file's (the free tail of a small file's last block).
	bool file_fragment(const owner& o, u64 offset_in_run, u8* out, u64* file_offset)
	{
		const node& n = nodes[o.ino];
		const u64 lbn = o.first + offset_in_run / frag;
		const u64 in_block = offset_in_run % frag;

		if (lbn + 1 == n.blocks && in_block >= n.last_frags)
		{
			return false;
		}

		const u64 offset = lbn * bsize + in_block * fsize;
		*file_offset = offset;

		if (offset >= n.size)
		{
			return true;
		}

		const u64 bytes = std::min(fsize, n.size - offset);

		if (n.directory)
		{
			std::memcpy(out, n.dir_data.data() + offset, bytes);
			return true;
		}

		fs::file& f = host_file(o.ino);

		if (f.read_at(offset, out, bytes) != bytes)
		{
			fmt::throw_exception("lv1: reading '%s' at 0x%x failed (%s)", n.host_path, offset, fs::g_tls_error);
		}

		return true;
	}

	// A fragment of the volume as the volume holds it
	void fragment(u64 f, u8* out, const owner** file_owner, u64* file_offset)
	{
		std::memset(out, 0, fsize);
		*file_owner = nullptr;

		const u64 c = f / fpg;
		const u64 in_cg = f % fpg;

		if (c == 0 && in_cg * fsize >= sblock_ufs2 && in_cg * fsize < sblock_ufs2 + sblock_size)
		{
			if (in_cg * fsize == sblock_ufs2)
			{
				make_superblock(out);
			}

			return;
		}

		if (in_cg >= sblkno && in_cg < cblkno)
		{
			if (in_cg == sblkno)
			{
				make_superblock(out);
			}

			return;
		}

		if (in_cg >= cblkno && in_cg < iblkno)
		{
			// The group's block takes fs_cgsize bytes from cblkno
			std::vector<u8> cg(bsize);
			make_cg(c, cg.data());
			std::memcpy(out, cg.data() + (in_cg - cblkno) * fsize, fsize);
			return;
		}

		if (in_cg >= iblkno && in_cg < dblkno)
		{
			const u64 first = c * ipg + (in_cg - iblkno) * inodes_per_frag;

			for (u64 i = 0; i < inodes_per_frag; i++)
			{
				make_inode(first + i, out + i * inode_size);
			}

			return;
		}

		if (f >= csaddr && f < csaddr + cs_frags)
		{
			// The cylinder groups' summaries (struct csum)
			const u64 first = (f - csaddr) * fsize / 16;

			for (u64 i = 0; i < fsize / 16 && first + i < ncg; i++)
			{
				be_out w{out + i * 16};
				w.put32(counts[first + i].ndir);
				w.put32(counts[first + i].nbfree);
				w.put32(counts[first + i].nifree);
				w.put32(counts[first + i].nffree);
			}

			return;
		}

		auto it = owners.upper_bound(f);

		if (it == owners.begin())
		{
			return;
		}

		--it;

		if (f - it->first >= it->second.frags)
		{
			return;
		}

		const owner& o = it->second;
		const u64 in_run = f - it->first;

		if (o.indirect)
		{
			if (in_run % frag == 0)
			{
				std::vector<u8> block(bsize);
				make_indirect(nodes[o.ino], o.first + in_run / frag, block.data());
				std::memcpy(out, block.data(), fsize);
			}
			else
			{
				std::vector<u8> block(bsize);
				make_indirect(nodes[o.ino], o.first + in_run / frag, block.data());
				std::memcpy(out, block.data() + in_run % frag * fsize, fsize);
			}

			return;
		}

		if (file_fragment(o, in_run, out, file_offset))
		{
			*file_owner = &o;
		}
	}
};

lv1_ufs2_volume::lv1_ufs2_volume(const std::string& host_root, u64 free_bytes)
	: m(std::make_unique<impl>())
{
	m->make(host_root, free_bytes);
}

lv1_ufs2_volume::~lv1_ufs2_volume() = default;

u64 lv1_ufs2_volume::sectors() const
{
	return m->size * (fsize / sector_size);
}

void lv1_ufs2_volume::read(u64 sector, u64 count, u8* out)
{
	std::array<u8, fsize> buf;

	for (u64 s = sector; s < sector + count;)
	{
		const u64 f = s / (fsize / sector_size);
		const u64 first = s % (fsize / sector_size);
		const u64 n = std::min(fsize / sector_size - first, sector + count - s);
		const owner* o;
		u64 offset;

		m->fragment(f, buf.data(), &o, &offset);
		std::memcpy(out + (s - sector) * sector_size, buf.data() + first * sector_size, n * sector_size);
		s += n;
	}
}

void lv1_ufs2_volume::write(u64 sector, u64 count, const u8* in)
{
	std::array<u8, fsize> now;
	std::array<u8, fsize> next;

	for (u64 s = sector; s < sector + count;)
	{
		const u64 f = s / (fsize / sector_size);
		const u64 first = s % (fsize / sector_size);
		const u64 n = std::min(fsize / sector_size - first, sector + count - s);
		const owner* o;
		u64 offset = 0;

		m->fragment(f, now.data(), &o, &offset);
		next = now;
		std::memcpy(next.data() + first * sector_size, in + (s - sector) * sector_size, n * sector_size);
		s += n;

		if (next == now)
		{
			continue;
		}

		const node* file = o ? &m->nodes[o->ino] : nullptr;

		if (!file || file->directory)
		{
			fmt::throw_exception("lv1: a write to fragment 0x%x of the disk's file system changes %s; changing the file system's structure is not implemented", f, file ? "a directory" : "its metadata or a free fragment");
		}

		// Bytes past the file's end are not part of the file
		const u64 bytes = offset < file->size ? std::min(fsize, file->size - offset) : 0;

		if (std::memcmp(next.data() + bytes, now.data() + bytes, fsize - bytes))
		{
			fmt::throw_exception("lv1: a write to '%s' at 0x%x goes past the file's end (0x%x bytes); changing a file's size is not implemented", file->host_path, offset, file->size);
		}

		fs::file& hf = m->host_file(o->ino);

		if (bytes && (hf.seek(offset), hf.write(next.data(), bytes)) != bytes)
		{
			fmt::throw_exception("lv1: writing '%s' at 0x%x failed (%s)", file->host_path, offset, fs::g_tls_error);
		}
	}
}
