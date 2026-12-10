#include "stdafx.h"
#include "lv1_flash.h"

#include "Emu/VFS.h"
#include "Utilities/File.h"

#include <map>
#include <mutex>
#include <set>

LOG_CHANNEL(lv1_flash);

namespace
{
	constexpr u32 sector_size = 512;
	constexpr u32 sectors_per_cluster = 32; // 16 KB clusters
	constexpr u32 cluster_size = sector_size * sectors_per_cluster;

	// A file or directory of the volume
	struct fat_node
	{
		std::string host_path;
		std::string name;
		bool directory = false;
		u64 size = 0;
		usz parent = 0;
		std::vector<usz> children;
		std::array<u8, 11> short_name{};
		bool needs_long_name = false;
		u32 first_cluster = 0;
		u32 clusters = 0;
		std::vector<u8> entries; // a directory's entries
	};

	bool short_name_char(char c)
	{
		return (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || std::string_view("!#$%&'()-@^_`{}~").find(c) != umax;
	}

	// The name as 8.3 when it is one already (upper case, valid characters, at most one dot)
	std::optional<std::array<u8, 11>> exact_short_name(const std::string& name)
	{
		const usz dot = name.find('.');
		const std::string base = name.substr(0, dot);
		const std::string ext = dot == umax ? "" : name.substr(dot + 1);

		if (base.empty() || base.size() > 8 || ext.size() > 3 || ext.find('.') != umax)
		{
			return std::nullopt;
		}

		std::array<u8, 11> result;
		result.fill(' ');

		for (usz i = 0; i < base.size(); i++)
		{
			if (!short_name_char(base[i]))
				return std::nullopt;
			result[i] = base[i];
		}

		for (usz i = 0; i < ext.size(); i++)
		{
			if (!short_name_char(ext[i]))
				return std::nullopt;
			result[8 + i] = ext[i];
		}

		return result;
	}

	// A "BASENA~N.EXT" alias for a long name, unique among the directory's
	std::array<u8, 11> alias_short_name(const std::string& name, std::set<std::array<u8, 11>>& taken)
	{
		const usz dot = name.rfind('.');
		std::string base, ext;

		for (usz i = 0; i < (dot == umax || dot == 0 ? name.size() : dot); i++)
		{
			const char c = static_cast<char>(std::toupper(static_cast<u8>(name[i])));

			if (c != ' ' && c != '.')
				base += short_name_char(c) ? c : '_';
		}

		if (dot != umax && dot != 0)
		{
			for (usz i = dot + 1; i < name.size() && ext.size() < 3; i++)
			{
				const char c = static_cast<char>(std::toupper(static_cast<u8>(name[i])));

				if (c != ' ')
					ext += short_name_char(c) ? c : '_';
			}
		}

		if (base.empty())
		{
			base = "_";
		}

		for (u32 n = 1;; n++)
		{
			const std::string tail = "~" + std::to_string(n);
			const std::string head = base.substr(0, 8 - tail.size());

			std::array<u8, 11> result;
			result.fill(' ');
			std::memcpy(result.data(), (head + tail).data(), head.size() + tail.size());
			std::memcpy(result.data() + 8, ext.data(), ext.size());

			if (taken.insert(result).second)
			{
				return result;
			}
		}
	}

	u8 short_name_checksum(const std::array<u8, 11>& name)
	{
		u8 sum = 0;

		for (u8 c : name)
			sum = static_cast<u8>(((sum & 1) << 7) + (sum >> 1) + c);

		return sum;
	}

	// The 13 UCS-2 characters a long name entry holds of the name: UTF-8 is decoded, characters outside the
	// basic plane become '_'
	std::u16string utf16_name(const std::string& name)
	{
		std::u16string result;

		for (usz i = 0; i < name.size();)
		{
			const u8 c = name[i];
			u32 cp = c;
			usz len = 1;

			if (c >= 0xf0)
				cp = '_', len = 4;
			else if (c >= 0xe0 && i + 2 < name.size())
				cp = (c & 0xf) << 12 | (name[i + 1] & 0x3f) << 6 | (name[i + 2] & 0x3f), len = 3;
			else if (c >= 0xc0 && i + 1 < name.size())
				cp = (c & 0x1f) << 6 | (name[i + 1] & 0x3f), len = 2;

			result += static_cast<char16_t>(cp);
			i += len;
		}

		return result;
	}

	u32 entry_count(const fat_node& node)
	{
		return node.needs_long_name ? static_cast<u32>((utf16_name(node.name).size() + 12) / 13 + 1) : 1;
	}

	struct fat_volume
	{
		std::vector<fat_node> nodes; // 0 is the root
		std::map<u32, usz> by_cluster; // first cluster -> node
		std::vector<u8> boot;
		std::vector<u16> fat;
		u32 fat_sectors = 0;
		u32 root_entries = 0;
		u32 data_start = 0;
		u64 total_sectors = 0;

		std::mutex mutex;
		usz open_node = umax;
		fs::file open_file;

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

			std::sort(entries.begin(), entries.end(), [](const auto& a, const auto& b) { return a.name < b.name; });
			std::set<std::array<u8, 11>> taken;

			// Names that are 8.3 already first, so that the aliases avoid them
			std::vector<std::optional<std::array<u8, 11>>> exact;

			for (const auto& entry : entries)
			{
				exact.push_back(exact_short_name(entry.name));

				if (exact.back() && !taken.insert(*exact.back()).second)
					exact.back().reset();
			}

			for (usz i = 0; i < entries.size(); i++)
			{
				fat_node node;
				node.host_path = nodes[index].host_path + entries[i].name + (entries[i].is_directory ? "/" : "");
				node.name = entries[i].name;
				node.directory = entries[i].is_directory;
				node.size = entries[i].is_directory ? 0 : entries[i].size;
				node.parent = index;
				node.needs_long_name = !exact[i];
				node.short_name = exact[i] ? *exact[i] : alias_short_name(entries[i].name, taken);

				nodes.push_back(std::move(node));
				nodes[index].children.push_back(nodes.size() - 1);
			}

			for (usz child : std::vector<usz>(nodes[index].children))
			{
				if (nodes[child].directory)
					scan(child);
			}
		}

		std::vector<u8> make_entries(usz index)
		{
			const fat_node& dir = nodes[index];
			std::vector<u8> out;

			const auto put = [&](const std::array<u8, 11>& name, u8 attr, u32 cluster, u32 size)
			{
				u8 e[32]{};
				std::memcpy(e, name.data(), 11);
				e[11] = attr;

				// 2009-01-01 00:00
				constexpr u16 date = (2009 - 1980) << 9 | 1 << 5 | 1;
				e[16] = e[18] = e[24] = date & 0xff;
				e[17] = e[19] = e[25] = date >> 8;

				e[26] = cluster & 0xff;
				e[27] = (cluster >> 8) & 0xff;
				e[28] = size & 0xff;
				e[29] = (size >> 8) & 0xff;
				e[30] = (size >> 16) & 0xff;
				e[31] = (size >> 24) & 0xff;
				out.insert(out.end(), std::begin(e), std::end(e));
			};

			if (index != 0)
			{
				std::array<u8, 11> dot, dotdot;
				dot.fill(' ');
				dotdot.fill(' ');
				dot[0] = dotdot[0] = dotdot[1] = '.';
				put(dot, 0x10, dir.first_cluster, 0);
				put(dotdot, 0x10, dir.parent ? nodes[dir.parent].first_cluster : 0, 0);
			}

			for (usz child : dir.children)
			{
				const fat_node& node = nodes[child];

				if (node.needs_long_name)
				{
					std::u16string name = utf16_name(node.name);
					const u32 parts = static_cast<u32>((name.size() + 12) / 13);
					name += u'\0';

					while (name.size() % 13)
						name += u'\xffff';

					const u8 checksum = short_name_checksum(node.short_name);

					for (u32 p = parts; p >= 1; p--)
					{
						u8 e[32]{};
						e[0] = static_cast<u8>(p | (p == parts ? 0x40 : 0));
						e[11] = 0x0f;
						e[13] = checksum;

						static constexpr u8 offsets[13]{1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30};

						for (u32 k = 0; k < 13; k++)
						{
							const char16_t c = (p - 1) * 13 + k < name.size() ? name[(p - 1) * 13 + k] : u'\xffff';
							e[offsets[k]] = c & 0xff;
							e[offsets[k] + 1] = c >> 8;
						}

						out.insert(out.end(), std::begin(e), std::end(e));
					}
				}

				put(node.short_name, node.directory ? 0x10 : 0x21, node.first_cluster, static_cast<u32>(node.size));
			}

			return out;
		}

		explicit fat_volume(const std::string& root)
		{
			nodes.emplace_back();
			nodes[0].host_path = root;
			nodes[0].directory = true;
			scan(0);

			// Clusters: every directory but the root, and every file, in order
			u32 next = 2;

			for (usz i = 1; i < nodes.size(); i++)
			{
				fat_node& node = nodes[i];
				u64 bytes = node.size;

				if (node.directory)
				{
					u32 count = 2;

					for (usz child : node.children)
						count += entry_count(nodes[child]);

					bytes = u64{count} * 32;
				}

				node.clusters = static_cast<u32>((bytes + cluster_size - 1) / cluster_size);

				if (node.clusters)
				{
					node.first_cluster = next;
					next += node.clusters;
					by_cluster.emplace(node.first_cluster, i);
				}
			}

			u32 root_count = 0;

			for (usz child : nodes[0].children)
				root_count += entry_count(nodes[child]);

			root_entries = std::max<u32>(512, (root_count + 15) / 16 * 16);

			for (usz i = 0; i < nodes.size(); i++)
			{
				if (nodes[i].directory)
					nodes[i].entries = make_entries(i);
			}

			// The volume is as large as region 2: as many clusters as fit after the boot sector, the two FATs that
			// map them and the root directory (FAT16 needs 4085 to 65524 of them)
			const u64 region_sectors = lv1_flash_regions[2].size;
			const u32 root_sectors = root_entries * 32 / sector_size;
			u32 cluster_count = static_cast<u32>((region_sectors - 1 - root_sectors) / sectors_per_cluster);

			while (1 + 2 * ((cluster_count + 2) * 2 + sector_size - 1) / sector_size + root_sectors + u64{cluster_count} * sectors_per_cluster > region_sectors)
			{
				cluster_count--;
			}

			ensure(cluster_count >= 4085 && cluster_count < 65525);

			if (next - 2 > cluster_count)
			{
				fmt::throw_exception("lv1: %s needs %u clusters of %u bytes, more than the 0x%x sectors of the flash's region 2 hold (%u)", root, next - 2, cluster_size, region_sectors, cluster_count);
			}

			fat.assign(cluster_count + 2, 0);
			fat[0] = 0xfff8;
			fat[1] = 0xffff;

			for (const auto& [first, index] : by_cluster)
			{
				for (u32 c = 0; c < nodes[index].clusters; c++)
					fat[first + c] = c + 1 < nodes[index].clusters ? static_cast<u16>(first + c + 1) : 0xffff;
			}

			fat_sectors = static_cast<u32>((fat.size() * 2 + sector_size - 1) / sector_size);
			data_start = 1 + 2 * fat_sectors + root_entries * 32 / sector_size;
			total_sectors = region_sectors;

			boot.assign(sector_size, 0);
			const u8 jump[3]{0xeb, 0x3c, 0x90};
			std::memcpy(boot.data(), jump, 3);
			std::memcpy(boot.data() + 3, "MSDOS5.0", 8);
			const auto put16 = [&](u32 at, u32 v) { boot[at] = v & 0xff; boot[at + 1] = (v >> 8) & 0xff; };
			const auto put32 = [&](u32 at, u64 v) { put16(at, v & 0xffff); put16(at + 2, (v >> 16) & 0xffff); };
			put16(11, sector_size);
			boot[13] = sectors_per_cluster;
			put16(14, 1); // reserved sectors
			boot[16] = 2; // FATs
			put16(17, root_entries);
			put16(19, total_sectors < 0x10000 ? static_cast<u32>(total_sectors) : 0);
			boot[21] = 0xf8;
			put16(22, fat_sectors);
			put16(24, 63);
			put16(26, 255);
			put32(32, total_sectors < 0x10000 ? 0 : total_sectors);
			boot[36] = 0x80;
			boot[38] = 0x29;
			put32(39, 0x0d3f1a5b);
			std::memcpy(boot.data() + 43, "NO NAME    FAT16   ", 19);
			boot[510] = 0x55;
			boot[511] = 0xaa;

			lv1_flash.notice("dev_flash as FAT16: %u files and directories from %s, %u clusters of %u bytes, %llu sectors", nodes.size() - 1, root, cluster_count, cluster_size, total_sectors);
		}

		void read_sector(u64 sector, u8* out)
		{
			std::memset(out, 0, sector_size);

			if (sector == 0)
			{
				std::memcpy(out, boot.data(), sector_size);
				return;
			}

			if (sector < 1 + 2 * u64{fat_sectors})
			{
				const u64 offset = ((sector - 1) % fat_sectors) * sector_size;

				for (u32 i = 0; i < sector_size / 2 && offset / 2 + i < fat.size(); i++)
				{
					out[i * 2] = fat[offset / 2 + i] & 0xff;
					out[i * 2 + 1] = fat[offset / 2 + i] >> 8;
				}

				return;
			}

			if (sector < data_start)
			{
				const u64 offset = (sector - 1 - 2 * u64{fat_sectors}) * sector_size;
				const auto& root = nodes[0].entries;

				if (offset < root.size())
					std::memcpy(out, root.data() + offset, std::min<u64>(sector_size, root.size() - offset));

				return;
			}

			const u64 cluster = (sector - data_start) / sectors_per_cluster + 2;
			const auto found = by_cluster.upper_bound(static_cast<u32>(cluster));

			if (found == by_cluster.begin())
			{
				return;
			}

			const usz index = std::prev(found)->second;
			const fat_node& node = nodes[index];

			if (cluster >= u64{node.first_cluster} + node.clusters)
			{
				return;
			}

			const u64 offset = (cluster - node.first_cluster) * cluster_size + (sector - data_start) % sectors_per_cluster * sector_size;

			if (node.directory)
			{
				if (offset < node.entries.size())
					std::memcpy(out, node.entries.data() + offset, std::min<u64>(sector_size, node.entries.size() - offset));

				return;
			}

			if (offset >= node.size)
			{
				return;
			}

			if (open_node != index)
			{
				open_file = fs::file(node.host_path);
				open_node = index;
			}

			if (open_file)
			{
				open_file.seek(offset);
				open_file.read(out, std::min<u64>(sector_size, node.size - offset));
			}
		}
	};

	fat_volume& dev_flash_volume()
	{
		static fat_volume s_volume([]
		{
			std::string root = vfs::get("/dev_flash/");

			if (root.empty())
			{
				root = fs::get_config_dir() + "dev_flash/";
			}

			return root;
		}());

		return s_volume;
	}
}

u64 lv1_flash_region_sectors(u64 region_id)
{
	if (region_id != 2)
	{
		return 0;
	}

	auto& volume = dev_flash_volume();
	std::lock_guard lock(volume.mutex);
	return volume.total_sectors;
}

void lv1_flash_read(u64 region_id, u64 sector, u64 count, u8* out)
{
	if (region_id != 2)
	{
		std::memset(out, 0, count * sector_size);
		return;
	}

	auto& volume = dev_flash_volume();
	std::lock_guard lock(volume.mutex);

	for (u64 i = 0; i < count; i++)
	{
		volume.read_sector(sector + i, out + i * sector_size);
	}
}
