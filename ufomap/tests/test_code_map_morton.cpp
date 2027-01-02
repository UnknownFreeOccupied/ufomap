#include <ufo/map/code.h>
#include <ufo/map/key.h>
#include <ufo/map/occupancy_map.h>
#include <ufo/map/occupancy_map_color.h>

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <random>
#include <sstream>
#include <unordered_map>
#include <vector>

namespace
{
void require(bool cond, char const* msg)
{
	if (!cond) {
		std::cerr << "FAIL: " << msg << "\n";
		std::exit(1);
	}
}

uint64_t refSplitBy3(uint32_t a)
{
	uint64_t out = 0;
	for (unsigned i = 0; i < 21; ++i) {
		if ((a >> i) & 1u) {
			out |= (uint64_t{1} << (3u * i));
		}
	}
	return out;
}

uint32_t refGet3Bits(uint64_t code)
{
	uint32_t out = 0;
	for (unsigned i = 0; i < 21; ++i) {
		if ((code >> (3u * i)) & 1ULL) {
			out |= (1u << i);
		}
	}
	return out;
}

uint64_t refToCode(uint32_t x, uint32_t y, uint32_t z)
{
	return refSplitBy3(x) | (refSplitBy3(y) << 1) | (refSplitBy3(z) << 2);
}

#if !defined(__BMI2__)
uint64_t refMoveAxis(uint64_t code, int axis, int offset)
{
	uint32_t coord = refGet3Bits(code >> axis);
	uint32_t moved = static_cast<uint32_t>(coord + static_cast<uint32_t>(offset));
	if (0 == axis) {
		return (code & 0x6DB6DB6DB6DB6DB6ULL) | refSplitBy3(moved);
	} else if (1 == axis) {
		return (code & 0x5B6DB6DB6DB6DB6DULL) | (refSplitBy3(moved) << 1);
	}
	return (code & 0xB6DB6DB6DB6DB6DBULL) | (refSplitBy3(moved) << 2);
}
#endif

void testMortonCoding()
{
	ufo::map::Key::Hash key_hash;

	// Exhaustive 8-bit values and top 5-bit values (covers all 256 LUT entries and 21-bit
	// top bits)
	for (uint32_t i = 0; i < 256; ++i) {
		ufo::map::Key k(i, i, i, 0);
		uint64_t expected = refToCode(i, i, i);
		require(ufo::map::Code::toCode(k) == expected, "toCode 8-bit mismatch");
		require(static_cast<uint64_t>(key_hash(k)) == expected, "Key::Hash 8-bit mismatch");
	}
	for (uint32_t hi = 0; hi < 32; ++hi) {
		uint32_t v = (hi << 16) | 0xA55Au;
		ufo::map::Key k(v, v ^ 0x1FFFFFu, (v + 12345u) & 0x1FFFFFu, 3);
		uint64_t expected = refToCode(k[0], k[1], k[2]);
		uint64_t got = ufo::map::Code::toCode(k);
		require(got == expected, "toCode high 5-bit mismatch");
		require(static_cast<uint64_t>(key_hash(k)) == expected,
		        "Key::Hash high 5-bit mismatch");
		ufo::map::Key decoded = ufo::map::Code(got, 3).toKey();
		require(decoded == k, "toKey round-trip mismatch");
	}

	// Boundary coordinates and wraparound offsets
	const uint32_t edges[] = {0u, 1u, 255u, 256u, 65535u, 65536u, 0x1FFFFEu, 0x1FFFFFu};
	const int offsets[] = {0,     1,      -1,       255,       -255,
	                       65536, -65536, 0x1FFFFF, -0x1FFFFF, 0x200000};
	for (uint32_t ex : edges) {
		for (uint32_t ey : edges) {
			for (uint32_t ez : edges) {
				uint64_t base_code = refToCode(ex, ey, ez);
				require(ufo::map::Code::toCode(ufo::map::Key(ex, ey, ez, 0)) == base_code,
				        "edge toCode mismatch");
				for (int off : offsets) {
#if !defined(__BMI2__)
					ufo::map::Code cx(base_code, 0);
					cx.moveX(off);
					require(cx.toKey(0) == ((ex + static_cast<uint32_t>(off)) & 0x1FFFFFu),
					        "edge moveX coord mismatch");
					require(cx.toKey(1) == ey && cx.toKey(2) == ez, "edge moveX clobbered y/z");

					ufo::map::Code cy(base_code, 0);
					cy.moveY(off);
					require(cy.toKey(1) == ((ey + static_cast<uint32_t>(off)) & 0x1FFFFFu),
					        "edge moveY coord mismatch");
					require(cy.toKey(0) == ex && cy.toKey(2) == ez, "edge moveY clobbered x/z");

					ufo::map::Code cz(base_code, 0);
					cz.moveZ(off);
					require(cz.toKey(2) == ((ez + static_cast<uint32_t>(off)) & 0x1FFFFFu),
					        "edge moveZ coord mismatch");
					require(cz.toKey(0) == ex && cz.toKey(1) == ey, "edge moveZ clobbered x/y");
#else
					int64_t nx = static_cast<int64_t>(ex) + off;
					int64_t ny = static_cast<int64_t>(ey) + off;
					int64_t nz = static_cast<int64_t>(ez) + off;
					if (nx >= 0 && nx <= 0x1FFFFF) {
						ufo::map::Code cx(base_code, 0);
						cx.moveX(off);
						require(cx.toKey(0) == static_cast<uint32_t>(nx), "bmi2 edge moveX");
						require(cx.toKey(1) == ey && cx.toKey(2) == ez, "bmi2 edge moveX y/z");
					}
					if (ny >= 0 && ny <= 0x1FFFFF) {
						ufo::map::Code cy(base_code, 0);
						cy.moveY(off);
						require(cy.toKey(1) == static_cast<uint32_t>(ny), "bmi2 edge moveY");
						require(cy.toKey(0) == ex && cy.toKey(2) == ez, "bmi2 edge moveY x/z");
					}
					if (nz >= 0 && nz <= 0x1FFFFF) {
						ufo::map::Code cz(base_code, 0);
						cz.moveZ(off);
						require(cz.toKey(2) == static_cast<uint32_t>(nz), "bmi2 edge moveZ");
						require(cz.toKey(0) == ex && cz.toKey(1) == ey, "bmi2 edge moveZ x/y");
					}
#endif
				}
			}
		}
	}

	// Randomized stress (including bit 63 semantics on non-BMI2 path)
	std::mt19937_64 rng(0x55464F4D4150ULL);
	for (int i = 0; i < 100000; ++i) {
		uint64_t r1 = rng();
		uint64_t r2 = rng();
		uint32_t x = static_cast<uint32_t>(r1 & 0x1FFFFFu);
		uint32_t y = static_cast<uint32_t>((r1 >> 21) & 0x1FFFFFu);
		uint32_t z = static_cast<uint32_t>((r1 >> 42) & 0x1FFFFFu);
		ufo::map::Key k(x, y, z, static_cast<ufo::map::DepthType>(i & 15));
		uint64_t c = ufo::map::Code::toCode(k);
		require(c == refToCode(x, y, z), "random toCode mismatch");
		require(static_cast<uint64_t>(key_hash(k)) == c, "random Key::Hash mismatch");

		int dx = static_cast<int>(static_cast<int32_t>(r2 & 0x3FFFFFu) - 0x200000);
		int dy = static_cast<int>(static_cast<int32_t>((r2 >> 21) & 0x3FFFFFu) - 0x200000);
		int dz = static_cast<int>(static_cast<int32_t>((r2 >> 42) & 0x3FFFFFu) - 0x200000);

#if !defined(__BMI2__)
		uint64_t raw = r2;
		ufo::map::Code cmx(raw, 0);
		cmx.moveX(dx);
		require(cmx.getCode() == refMoveAxis(raw, 0, dx), "random moveX raw mismatch");
		ufo::map::Code cmy(raw, 0);
		cmy.moveY(dy);
		require(cmy.getCode() == refMoveAxis(raw, 1, dy), "random moveY raw mismatch");
		ufo::map::Code cmz(raw, 0);
		cmz.moveZ(dz);
		require(cmz.getCode() == refMoveAxis(raw, 2, dz), "random moveZ raw mismatch");
#else
		ufo::map::Code cm(c, 0);
		int sdx = static_cast<int>((x & 0xFFu) + 1u) - static_cast<int>(x & 0xFFu);
		if (x < 0x1FFFFFu) {
			cm.moveX(sdx);
			require(cm.toKey(0) == x + 1u, "bmi2 moveX");
		}
		if (y < 0x1FFFFFu) {
			cm.moveY(1);
			require(cm.toKey(1) == y + 1u, "bmi2 moveY");
		}
		if (z < 0x1FFFFFu) {
			cm.moveZ(1);
			require(cm.toKey(2) == z + 1u, "bmi2 moveZ");
		}
#endif
	}
}

void testCodeMap()
{
	// Edge case: power = 0 (must not shift by 64) + same-code distinct-depth collision
	{
		ufo::map::CodeMap<int> m(0);
		require(m.empty(), "power=0 empty");
		require(m.bucket_count() == 1, "power=0 bucket_count");
		require(m.begin() == m.end(), "empty begin==end");
		require(m.begin() == ufo::map::CodeMap<int>::CodeMapIterator(),
		        "empty begin==default iterator");
		// Code(0, 0) and Code(0, 2) both map to slot 0 at slot_power=1 (forces findSlot depth
		// check)
		require(m.try_emplace(ufo::map::Code(0, 0), 10).second, "same code depth 0");
		require(m.try_emplace(ufo::map::Code(0, 2), 30).second, "same code depth 2");
		require(!m.try_emplace(ufo::map::Code(0, 0), 99).second, "power=0 duplicate");
		require(m.try_emplace(ufo::map::Code(7, 0), 42).second, "power=0 insert 7,0");
		require(m.try_emplace(ufo::map::Code(7, 1), 100).second, "power=0 insert 7,1");
		require(m.size() == 4, "power=0 size 4");
		m.rehash(0);
		require(m.size() == 4, "rehash(0) preserves entries");
		require(m[ufo::map::Code(0, 0)] == 10 && m[ufo::map::Code(0, 2)] == 30 &&
		            m[ufo::map::Code(7, 0)] == 42 && m[ufo::map::Code(7, 1)] == 100,
		        "rehash(0) values");
	}

	// High max_load_factor (> 1.0) must still keep open addressing functional
	{
		ufo::map::CodeMap<int> m(2);
		m.max_load_factor(4.0f);
		for (uint64_t i = 0; i < 64; ++i) {
			require(m.try_emplace(ufo::map::Code(i, 0), static_cast<int>(i * 3)).second,
			        "high load factor insert");
		}
		require(m.size() == 64, "high load factor size");
		for (uint64_t i = 0; i < 64; ++i) {
			require(m[ufo::map::Code(i, 0)] == static_cast<int>(i * 3),
			        "high load factor lookup");
		}
	}

	// Non-trivial value type (std::vector<int>) and operator[] + swap + clear + iterator
	{
		ufo::map::CodeMap<std::vector<int>> m(4);
		m.reserve(100);
		for (uint64_t i = 0; i < 150; ++i) {
			ufo::map::Code c(i * 17, static_cast<ufo::map::DepthType>(i % 5));
			m[c].push_back(static_cast<int>(i));
			m[c].push_back(static_cast<int>(i + 1));
		}
		require(m.size() == 150, "vector map size");
		std::size_t seen = 0;
		for (auto it = m.begin(); it != m.end(); it++) {
			require(it->second.size() == 2, "vector element count");
			++seen;
		}
		require(seen == 150, "iterator count");

		ufo::map::CodeMap<std::vector<int>> other(3);
		m.swap(other);
		require(m.empty() && other.size() == 150, "swap check");
		other.clear();
		require(other.empty() && other.begin() == other.end(), "clear check");
		require(other.try_emplace(ufo::map::Code(1, 0), std::vector<int>{9}).second,
		        "reinsert after clear");
		require(other[ufo::map::Code(1, 0)][0] == 9, "value after clear");
	}

	// Large contiguous Morton block (stresses clustering & rehash across growth thresholds)
	{
		ufo::map::CodeMap<float> m(10);
		std::unordered_map<uint64_t, float> ref;
		ref.reserve(20000);
		for (uint32_t x = 32700; x < 32730; ++x) {
			for (uint32_t y = 32700; y < 32730; ++y) {
				for (uint32_t z = 32700; z < 32720; ++z) {
					ufo::map::Code c(ufo::map::Key(x, y, z, 0));
					float v = static_cast<float>((x + y + z) & 255u);
					bool ins = m.try_emplace(c, v).second;
					require(ins, "contiguous block first insert");
					require(!m.try_emplace(c, -1.0f).second, "contiguous block duplicate");
					ref[c.getCode()] = v;
				}
			}
		}
		require(m.size() == ref.size(), "contiguous block size");
		std::size_t matched = 0;
		for (auto const& [code, val] : m) {
			auto it = ref.find(code.getCode());
			require(it != ref.end() && it->second == val, "contiguous block entry mismatch");
			++matched;
		}
		require(matched == ref.size(), "contiguous block iteration count");
	}
}

void testOccupancyMapIntegration()
{
	ufo::map::OccupancyMap map(0.1, 16, true);
	ufo::map::Point3 origin(0.0, 0.0, 1.0);
	ufo::map::PointCloud cloud;
	for (int ix = -10; ix <= 10; ++ix) {
		for (int iy = -10; iy <= 10; ++iy) {
			cloud.push_back(ufo::map::Point3(3.0, ix * 0.2, 1.0 + iy * 0.1));
		}
	}
	map.insertPointCloudDiscrete(origin, cloud, 10.0, 0, false, 0, false);
	require(map.isOccupied(ufo::map::Point3(3.0, 0.0, 1.0)), "hit voxel must be occupied");
	require(map.isFree(ufo::map::Point3(1.5, 0.0, 1.0)), "ray interior must be free");
	require(map.isUnknown(ufo::map::Point3(-3.0, 0.0, 1.0)),
	        "behind sensor must be unknown");

	// Serialization round-trip
	std::stringstream ss(std::ios_base::in | std::ios_base::out | std::ios_base::binary);
	require(map.write(ss, false, 0), "map write");
	ufo::map::OccupancyMap loaded(0.1, 16, true);
	require(loaded.read(ss), "map read");
	require(loaded.getNumLeafNodes() == map.getNumLeafNodes(), "round-trip leaf count");
	require(loaded.isOccupied(ufo::map::Point3(3.0, 0.0, 1.0)), "round-trip occupied");
	require(loaded.isFree(ufo::map::Point3(1.5, 0.0, 1.0)), "round-trip free");

	// OccupancyMapColor integration
	ufo::map::OccupancyMapColor cmap(0.1, 16, true);
	ufo::map::PointCloudColor ccloud;
	for (std::size_t i = 0; i < cloud.size(); ++i) {
		ccloud.push_back(ufo::map::Point3Color(cloud[i], ufo::map::Color(10, 20, 30)));
	}
	cmap.insertPointCloudDiscrete(origin, ccloud, 10.0, 0, false, 0, false);
	require(cmap.isOccupied(ufo::map::Point3(3.0, 0.0, 1.0)), "color map hit occupied");
	require(cmap.isFree(ufo::map::Point3(1.5, 0.0, 1.0)), "color map interior free");
}
}  // namespace

int main()
{
	testMortonCoding();
	testCodeMap();
	testOccupancyMapIntegration();
	std::cout << "PASS: test_code_map_morton\n";
	return 0;
}
