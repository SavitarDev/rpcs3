#include "stdafx.h"
#include "lv1_iso9660.h"

#include "Utilities/File.h"
#include "Utilities/StrUtil.h"

#include <map>
#include <optional>
#include <mutex>

LOG_CHANNEL(iso_log, "lv1_iso9660");

namespace
{
	constexpr u32 sector_size = 2048;

	// The fields ISO 9660 writes in both byte orders (ECMA-119 7.2.3, 7.3.3)
	void both16(u8* at, u16 value)
	{
		at[0] = value & 0xff;
		at[1] = value >> 8;
		at[2] = value >> 8;
		at[3] = value & 0xff;
	}

	void both32(u8* at, u32 value)
	{
		for (u32 i = 0; i < 4; i++)
		{
			at[i] = (value >> (i * 8)) & 0xff;
			at[7 - i] = (value >> (i * 8)) & 0xff;
		}
	}

	void le32(u8* at, u32 value)
	{
		for (u32 i = 0; i < 4; i++)
			at[i] = (value >> (i * 8)) & 0xff;
	}

	void be32(u8* at, u32 value)
	{
		for (u32 i = 0; i < 4; i++)
			at[3 - i] = (value >> (i * 8)) & 0xff;
	}

	void padded(u8* at, std::string_view text, usz size)
	{
		std::memset(at, ' ', size);
		std::memcpy(at, text.data(), std::min(size, text.size()));
	}

	struct iso_node
	{
		std::string host_path;
		std::string name; // the identifier on the volume ("NAME.EXT;1" for a file)
		bool directory = false;
		u64 size = 0;
		usz parent = 0;
		std::vector<usz> children;
		u32 extent = 0; // first sector
		u32 directory_number = 0; // in the path table, from 1
	};

	// A directory record (ECMA-119 9.1): its length, the extent and data length in both orders, the recording
	// date (here 2000-01-01), the flags (bit 1: a directory), the volume sequence number and the identifier
	std::vector<u8> directory_record(std::string_view identifier, u32 extent, u32 length, bool directory)
	{
		const usz size = 33 + identifier.size() + (identifier.size() % 2 == 0 ? 1 : 0);
		std::vector<u8> r(size, 0);
		r[0] = static_cast<u8>(size);
		both32(&r[2], extent);
		both32(&r[10], length);
		r[18] = 100; // years since 1900
		r[19] = 1;
		r[20] = 1;
		r[25] = directory ? 2 : 0;
		both16(&r[28], 1);
		r[32] = static_cast<u8>(identifier.size());
		std::memcpy(&r[33], identifier.data(), identifier.size());
		return r;
	}

	struct folder_disc final : lv1_folder_disc
	{
		std::vector<iso_node> nodes; // 0 is the root
		std::vector<u8> metadata; // the sectors from 0 to the end of the last directory
		std::map<u32, usz> files; // first sector -> file node
		u64 total = 0;

		std::mutex mutex;
		usz open_node = umax;
		fs::file open_file;

		u64 sectors() const override { return total; }

		static std::string identifier(const std::string& host_name, bool directory)
		{
			std::string name;

			for (char c : host_name)
				name += static_cast<char>(std::toupper(static_cast<u8>(c)));

			return directory ? name : name + ";1";
		}

		void scan(usz index)
		{
			fs::dir dir(nodes[index].host_path);

			if (!dir)
			{
				return;
			}

			std::vector<fs::dir_entry> entries;

			for (const auto& entry : dir)
			{
				if (entry.name != "." && entry.name != "..")
					entries.push_back(entry);
			}

			for (const auto& entry : entries)
			{
				iso_node node;
				node.host_path = nodes[index].host_path + entry.name + (entry.is_directory ? "/" : "");
				node.name = identifier(entry.name, entry.is_directory);
				node.directory = entry.is_directory;
				node.size = entry.is_directory ? 0 : entry.size;
				node.parent = index;

				if (node.size > 0xffffffffull)
				{
					iso_log.error("'%s' is larger than 4 GB, which one extent cannot hold: it is left out", node.host_path);
					continue;
				}

				nodes.push_back(std::move(node));
				nodes[index].children.push_back(nodes.size() - 1);
			}

			// The records of a directory are sorted by identifier (ECMA-119 9.3)
			std::sort(nodes[index].children.begin(), nodes[index].children.end(), [&](usz a, usz b) { return nodes[a].name < nodes[b].name; });

			for (usz child : std::vector<usz>(nodes[index].children))
			{
				if (nodes[child].directory)
					scan(child);
			}
		}

		// A directory's records, the "." and ".." ones first; a record does not cross a sector (ECMA-119 6.8.1.1)
		std::vector<u8> directory_contents(usz index) const
		{
			std::vector<u8> out;

			const auto put = [&](const std::vector<u8>& record)
			{
				const usz in_sector = out.size() % sector_size;

				if (in_sector + record.size() > sector_size)
				{
					out.resize(out.size() + (sector_size - in_sector), 0);
				}

				out.insert(out.end(), record.begin(), record.end());
			};

			const iso_node& dir = nodes[index];
			const iso_node& parent = nodes[dir.parent];
			put(directory_record(std::string_view("\0", 1), dir.extent, static_cast<u32>(dir.size), true));
			put(directory_record(std::string_view("\1", 1), parent.extent, static_cast<u32>(parent.size), true));

			for (usz child : dir.children)
			{
				const iso_node& node = nodes[child];
				put(directory_record(node.name, node.extent, static_cast<u32>(node.size), node.directory));
			}

			return out;
		}

		u32 directory_bytes(usz index) const
		{
			// The records' lengths alone, with the sector padding
			u32 bytes = 0;

			const auto add = [&](usz record)
			{
				if (bytes % sector_size + record > sector_size)
					bytes += sector_size - bytes % sector_size;
				bytes += static_cast<u32>(record);
			};

			add(34);
			add(34);

			for (usz child : nodes[index].children)
			{
				const usz length = nodes[child].name.size();
				add(33 + length + (length % 2 == 0 ? 1 : 0));
			}

			return (bytes + sector_size - 1) / sector_size * sector_size;
		}

		// The path table (ECMA-119 9.4): the directories in breadth-first order, each with its parent's number
		std::vector<u8> path_table(const std::vector<usz>& order, bool big_endian) const
		{
			std::vector<u8> out;

			for (usz index : order)
			{
				const iso_node& node = nodes[index];
				const std::string name = index == 0 ? std::string(1, '\0') : node.name;
				std::vector<u8> r(8 + name.size() + (name.size() % 2), 0);
				r[0] = static_cast<u8>(name.size());
				(big_endian ? be32 : le32)(&r[2], node.extent);
				const u16 parent = static_cast<u16>(nodes[node.parent].directory_number);
				r[6] = big_endian ? parent >> 8 : parent & 0xff;
				r[7] = big_endian ? parent & 0xff : parent >> 8;
				std::memcpy(&r[8], name.data(), name.size());
				out.insert(out.end(), r.begin(), r.end());
			}

			return out;
		}

		explicit folder_disc(const std::string& root)
		{
			nodes.emplace_back();
			nodes[0].host_path = root;
			nodes[0].directory = true;
			scan(0);

			// The directories in breadth-first order, by parent then by identifier, as the path table lists them
			std::vector<usz> order{0};

			for (usz i = 0; i < order.size(); i++)
			{
				nodes[order[i]].directory_number = static_cast<u32>(i + 1);

				for (usz child : nodes[order[i]].children)
				{
					if (nodes[child].directory)
						order.push_back(child);
				}
			}

			// The sizes first, then the layout: the system area (0..15), the primary volume descriptor (16), the
			// terminator (17), the little- and big-endian path tables, the directories, then the files.
			// The places are those of the PlayStation 2's discs: the L path table at 0x101 and the M one at 0x103
			// (each with room for its optional copy), the root directory from 0x105 (the sectors before are the
			// UDF bridge's on a pressed disc). The PlayStation 2's side reads 16 sectors from 0x101 after the
			// volume descriptor, the path table and the root directory together, as it does with a pressed disc.
			for (usz index : order)
				nodes[index].size = directory_bytes(index);

			const u32 table_size = static_cast<u32>(path_table(order, false).size());
			const u32 table_sectors = std::max<u32>((table_size + sector_size - 1) / sector_size, 2);
			const u32 l_table = 0x101;
			const u32 m_table = l_table + table_sectors;
			u32 next = m_table + table_sectors;

			for (usz index : order)
			{
				nodes[index].extent = next;
				next += static_cast<u32>(nodes[index].size / sector_size);
			}

			const u32 metadata_end = next;

			for (usz index : order)
			{
				for (usz child : nodes[index].children)
				{
					iso_node& node = nodes[child];

					if (node.directory)
						continue;

					node.extent = next;
					next += static_cast<u32>((node.size + sector_size - 1) / sector_size);

					if (node.size)
						files.emplace(node.extent, child);
				}
			}

			total = next;
			metadata.assign(u64{metadata_end} * sector_size, 0);

			// The primary volume descriptor (ECMA-119 8.4). "PLAYSTATION" is the system identifier the
			// PlayStation 2's discs carry.
			u8* pvd = &metadata[16 * sector_size];
			pvd[0] = 1;
			std::memcpy(pvd + 1, "CD001", 5);
			pvd[6] = 1;
			padded(pvd + 8, "PLAYSTATION", 32);
			padded(pvd + 40, "", 32);
			both32(pvd + 80, static_cast<u32>(total));
			both16(pvd + 120, 1);
			both16(pvd + 124, 1);
			both16(pvd + 128, sector_size);
			both32(pvd + 132, table_size);
			le32(pvd + 140, l_table);
			be32(pvd + 148, m_table);
			const auto root_record = directory_record(std::string_view("\0", 1), nodes[0].extent, static_cast<u32>(nodes[0].size), true);
			std::memcpy(pvd + 156, root_record.data(), 34);
			padded(pvd + 190, "", 128 * 4 + 37 * 3);

			for (u32 date : {813u, 830u, 847u, 864u})
			{
				std::memset(pvd + date, '0', 16);
				pvd[date + 16] = 0;
			}

			pvd[881] = 1;

			// The terminator (8.3)
			u8* terminator = &metadata[17 * sector_size];
			terminator[0] = 255;
			std::memcpy(terminator + 1, "CD001", 5);
			terminator[6] = 1;

			const auto l = path_table(order, false);
			const auto m = path_table(order, true);
			std::memcpy(&metadata[u64{l_table} * sector_size], l.data(), l.size());
			std::memcpy(&metadata[u64{m_table} * sector_size], m.data(), m.size());

			for (usz index : order)
			{
				const auto contents = directory_contents(index);
				std::memcpy(&metadata[u64{nodes[index].extent} * sector_size], contents.data(), contents.size());
			}

			iso_log.notice("'%s' as an ISO 9660 volume: %u files and directories, %u sectors", root, nodes.size() - 1, total);
		}

		void read(u64 lba, u32 count, u8* out) override
		{
			std::lock_guard lock(mutex);

			for (u32 i = 0; i < count; i++, lba++)
			{
				u8* sector = out + u64{i} * sector_size;
				std::memset(sector, 0, sector_size);

				if (lba < metadata.size() / sector_size)
				{
					std::memcpy(sector, &metadata[lba * sector_size], sector_size);
					continue;
				}

				const auto found = files.upper_bound(static_cast<u32>(lba));

				if (found == files.begin())
				{
					continue;
				}

				const usz index = std::prev(found)->second;
				const iso_node& node = nodes[index];
				const u64 offset = (lba - node.extent) * sector_size;

				if (offset >= node.size)
				{
					continue;
				}

				if (open_node != index)
				{
					open_file = fs::file(node.host_path);
					open_node = index;
				}

				if (open_file)
				{
					open_file.seek(offset);
					open_file.read(sector, std::min<u64>(sector_size, node.size - offset));
				}
			}
		}
	};
}

std::shared_ptr<lv1_folder_disc> lv1_folder_disc::open(const std::string& path)
{
	if (path.empty() || !fs::is_dir(path))
	{
		return nullptr;
	}

	std::string root = path;

	if (root.back() != '/' && root.back() != '\\')
	{
		root += '/';
	}

	return std::make_shared<folder_disc>(root);
}

namespace
{
	struct image_disc final : lv1_folder_disc
	{
		fs::file file;
		std::mutex mutex;
		u64 count = 0;
		u64 layer1 = 0;

		u64 sectors() const override
		{
			return count;
		}

		u64 layer1_start() const override
		{
			return layer1;
		}

		bool image() const override
		{
			return true;
		}

		void read(u64 lba, u32 sectors, u8* out) override
		{
			std::memset(out, 0, u64{sectors} * sector_size);

			if (lba >= count)
			{
				return;
			}

			const u64 size = std::min<u64>(sectors, count - lba) * sector_size;

			std::lock_guard lock(mutex);

			if (file.read_at(lba * sector_size, out, size) != size)
			{
				iso_log.error("Image: reading %u sectors from 0x%x failed (%s)", sectors, lba, fs::g_tls_error);
			}
		}

		// A primary volume descriptor (ECMA-119 8.4: type 1, "CD001") in the sector at lba, and the volume
		// space size it gives (byte 80, the little-endian half of a both-endian field)
		std::optional<u32> volume_size(u64 lba)
		{
			u8 pvd[sector_size];
			read(lba, 1, pvd);

			if (pvd[0] != 1 || std::memcmp(pvd + 1, "CD001", 5) != 0)
			{
				return std::nullopt;
			}

			return u32{pvd[80]} | u32{pvd[81]} << 8 | u32{pvd[82]} << 16 | u32{pvd[83]} << 24;
		}
	};
}

std::shared_ptr<lv1_folder_disc> lv1_folder_disc::open_image(const std::string& path)
{
	const auto is_image = [](std::string_view name)
	{
		return name.size() > 4 && fmt::to_lower(name.substr(name.size() - 4)) == ".iso";
	};

	// The image itself (vfs.yml ends every path with a separator)
	std::string file = path;

	while (!file.empty() && (file.back() == '/' || file.back() == '\\'))
	{
		file.pop_back();
	}

	if (!is_image(file) || !fs::is_file(file))
	{
		// A folder holding one image and no SYSTEM.CNF
		if (path.empty() || !fs::is_dir(path) || fs::is_file(path + "/SYSTEM.CNF"))
		{
			return nullptr;
		}

		std::string image;

		for (const auto& entry : fs::dir(path))
		{
			if (!entry.is_directory && is_image(entry.name))
			{
				if (!image.empty())
				{
					iso_log.error("'%s' holds more than one disc image ('%s', '%s'): name the image itself", path, image, entry.name);
					return nullptr;
				}

				image = entry.name;
			}
		}

		if (image.empty())
		{
			return nullptr;
		}

		file = path + (path.back() == '/' || path.back() == '\\' ? "" : "/") + image;
	}

	auto disc = std::make_shared<image_disc>();

	if (!disc->file.open(file))
	{
		iso_log.error("Image '%s' could not be opened (%s)", file, fs::g_tls_error);
		return nullptr;
	}

	if (disc->file.size() % sector_size)
	{
		iso_log.error("Image '%s' is not whole 2048-byte sectors (0x%x bytes)", file, disc->file.size());
		return nullptr;
	}

	disc->count = disc->file.size() / sector_size;

	const auto layer0 = disc->volume_size(16);

	if (!layer0)
	{
		iso_log.error("Image '%s' has no ISO 9660 volume (no primary volume descriptor in sector 16)", file);
		return nullptr;
	}

	if (*layer0 < disc->count && disc->volume_size(*layer0))
	{
		disc->layer1 = *layer0;
	}

	iso_log.notice("Disc image '%s': %u sectors, %s", file, disc->count, disc->layer1 ? fmt::format("two layers, layer 1 from sector %u", disc->layer1) : std::string("one layer"));
	return disc;
}
