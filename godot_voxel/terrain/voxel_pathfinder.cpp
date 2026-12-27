#include "voxel_pathfinder.h"
#include "../meshers/blocky/voxel_mesher_blocky.h"
#include "../storage/voxel_buffer.h"
#include "../util/godot/core/class_db.h"
#include "../util/godot/core/string.h"
#include "../util/math/funcs.h"
#include "../util/profiling.h"
#include "fixed_lod/voxel_terrain.h"

#include <cmath>

namespace zylann::voxel {

namespace {

inline float octile_heuristic_3d(Vector3i a, Vector3i b, bool allow_diagonal) {
	const int dx = Math::abs(a.x - b.x);
	const int dy = Math::abs(a.y - b.y);
	const int dz = Math::abs(a.z - b.z);
	if (!allow_diagonal) {
		return static_cast<float>(dx + dy + dz);
	}
	const int dmin = math::min(dx, dz);
	const int dmax = math::max(dx, dz);
	// Octile on XZ + Manhattan on Y
	return static_cast<float>(dmax - dmin) + 1.4142135f * static_cast<float>(dmin) + static_cast<float>(dy);
}

inline uint32_t hash_vec3i(const Vector3i &v) {
	uint32_t h = static_cast<uint32_t>(v.x) * 73856093u;
	h ^= static_cast<uint32_t>(v.y) * 19349663u;
	h ^= static_cast<uint32_t>(v.z) * 83492791u;
	return h;
}

inline bool is_solid_support(VoxelPathfinder::BlockCategory cat, bool can_swim) {
	switch (cat) {
		case VoxelPathfinder::BLOCK_SOLID:
		case VoxelPathfinder::BLOCK_STEP_HALF:
			return true;
		case VoxelPathfinder::BLOCK_LIQUID:
			return can_swim;
		default:
			return false;
	}
}

} // namespace

VoxelPathfinder::VoxelPathfinder() {
	for (int i = 0; i < 8; ++i) {
		_category_tags_masks[i] = 0;
	}
}

void VoxelPathfinder::set_terrain(Node *terrain_node) {
	if (terrain_node == nullptr) {
		_data.reset();
		_library.unref();
		_baked_lib_cached = nullptr;
		return;
	}
	VoxelTerrain *terrain = Object::cast_to<VoxelTerrain>(terrain_node);
	ERR_FAIL_COND_MSG(terrain == nullptr, "VoxelPathfinder.set_terrain expects a VoxelTerrain node");

	Ref<VoxelBlockyLibraryBase> lib;
	Ref<VoxelMesherBlocky> mesher = terrain->get_mesher();
	if (mesher.is_valid()) {
		lib = mesher->get_library();
	}
	set_voxel_data(terrain->get_storage_shared(), lib);
}

void VoxelPathfinder::set_voxel_data(std::shared_ptr<VoxelData> data, Ref<VoxelBlockyLibraryBase> library) {
	_data = std::move(data);
	_library = library;
	_baked_lib_cached = nullptr;
	if (_data != nullptr) {
		_block_size_po2 = static_cast<int>(_data->get_block_size_po2());
		_block_size_mask = static_cast<int>(_data->get_block_size()) - 1;
	}
}

bool VoxelPathfinder::is_ready() const {
	return _data != nullptr;
}

void VoxelPathfinder::set_block_category(int block_id, int category) {
	ERR_FAIL_COND(block_id < 0);
	ERR_FAIL_COND(category < 0 || category > BLOCK_DOOR_CLOSED);
	_category_by_id[static_cast<uint32_t>(block_id)] = static_cast<uint8_t>(category);
}

void VoxelPathfinder::set_block_category_by_name(const String &block_name, int category) {
	ERR_FAIL_COND(block_name.is_empty());
	ERR_FAIL_COND(category < 0 || category > BLOCK_DOOR_CLOSED);
	_category_by_name[zylann::godot::to_std_string(block_name)] = static_cast<uint8_t>(category);
}

void VoxelPathfinder::clear_block_categories() {
	_category_by_id.clear();
	_category_by_name.clear();
}

void VoxelPathfinder::set_category_tags_mask(int category, uint32_t tags_mask) {
	ERR_FAIL_INDEX(category, 8);
	_category_tags_masks[category] = tags_mask;
}

uint32_t VoxelPathfinder::get_category_tags_mask(int category) const {
	ERR_FAIL_INDEX_V(category, 8, 0);
	return _category_tags_masks[category];
}

void VoxelPathfinder::clear_category_tags_masks() {
	for (int i = 0; i < 8; ++i) {
		_category_tags_masks[i] = 0;
	}
}

void VoxelPathfinder::set_width(int width) {
	_profile.width = math::max(width, 1);
}

void VoxelPathfinder::set_height(int height) {
	_profile.height = math::max(height, 1);
}

void VoxelPathfinder::set_max_step_up(int step) {
	_profile.max_step_up = math::max(step, 0);
}

void VoxelPathfinder::set_max_drop_down(int drop) {
	_profile.max_drop_down = math::max(drop, 0);
}

void VoxelPathfinder::set_max_iterations(int max_iter) {
	_profile.max_iterations = math::clamp(max_iter, 16, 200000);
}

void VoxelPathfinder::set_heuristic_weight(float weight) {
	_profile.heuristic_weight = math::clamp(weight, 1.0f, 4.0f);
}

void VoxelPathfinder::set_max_radius(int radius) {
	_profile.max_radius = math::clamp(radius, 1, 512);
}

void VoxelPathfinder::set_agent_profile(const Dictionary &p) {
	if (p.has("width")) {
		set_width(int(p["width"]));
	}
	if (p.has("height")) {
		set_height(int(p["height"]));
	}
	if (p.has("max_step_up")) {
		set_max_step_up(int(p["max_step_up"]));
	}
	if (p.has("max_drop_down")) {
		set_max_drop_down(int(p["max_drop_down"]));
	}
	if (p.has("can_swim")) {
		_profile.can_swim = bool(p["can_swim"]);
	}
	if (p.has("avoid_water")) {
		_profile.avoid_water = bool(p["avoid_water"]);
	}
	if (p.has("avoid_hazards")) {
		_profile.avoid_hazards = bool(p["avoid_hazards"]);
	}
	if (p.has("can_open_doors")) {
		_profile.can_open_doors = bool(p["can_open_doors"]);
	}
	if (p.has("allow_diagonal")) {
		_profile.allow_diagonal = bool(p["allow_diagonal"]);
	}
	if (p.has("allow_partial_path")) {
		_profile.allow_partial_path = bool(p["allow_partial_path"]);
	}
	if (p.has("smooth_path")) {
		_profile.smooth_path = bool(p["smooth_path"]);
	}
	if (p.has("cost_straight")) {
		_profile.cost_straight = math::max(float(p["cost_straight"]), 0.01f);
	}
	if (p.has("cost_diagonal")) {
		_profile.cost_diagonal = math::max(float(p["cost_diagonal"]), 0.01f);
	}
	if (p.has("cost_step_up")) {
		_profile.cost_step_up = math::max(float(p["cost_step_up"]), 0.0f);
	}
	if (p.has("cost_drop_base")) {
		_profile.cost_drop_base = math::max(float(p["cost_drop_base"]), 0.0f);
	}
	if (p.has("cost_drop_per_block")) {
		_profile.cost_drop_per_block = math::max(float(p["cost_drop_per_block"]), 0.0f);
	}
	if (p.has("cost_liquid")) {
		_profile.cost_liquid = math::max(float(p["cost_liquid"]), 0.0f);
	}
	if (p.has("cost_hazard")) {
		_profile.cost_hazard = math::max(float(p["cost_hazard"]), 0.0f);
	}
	if (p.has("cost_door_closed")) {
		_profile.cost_door_closed = math::max(float(p["cost_door_closed"]), 0.0f);
	}
	if (p.has("max_iterations")) {
		set_max_iterations(int(p["max_iterations"]));
	}
	if (p.has("heuristic_weight")) {
		set_heuristic_weight(float(p["heuristic_weight"]));
	}
	if (p.has("max_radius")) {
		set_max_radius(int(p["max_radius"]));
	}
}

Dictionary VoxelPathfinder::get_agent_profile() const {
	Dictionary d;
	d["width"] = _profile.width;
	d["height"] = _profile.height;
	d["max_step_up"] = _profile.max_step_up;
	d["max_drop_down"] = _profile.max_drop_down;
	d["can_swim"] = _profile.can_swim;
	d["avoid_water"] = _profile.avoid_water;
	d["avoid_hazards"] = _profile.avoid_hazards;
	d["can_open_doors"] = _profile.can_open_doors;
	d["allow_diagonal"] = _profile.allow_diagonal;
	d["allow_partial_path"] = _profile.allow_partial_path;
	d["smooth_path"] = _profile.smooth_path;
	d["cost_straight"] = _profile.cost_straight;
	d["cost_diagonal"] = _profile.cost_diagonal;
	d["cost_step_up"] = _profile.cost_step_up;
	d["cost_drop_base"] = _profile.cost_drop_base;
	d["cost_drop_per_block"] = _profile.cost_drop_per_block;
	d["cost_liquid"] = _profile.cost_liquid;
	d["cost_hazard"] = _profile.cost_hazard;
	d["cost_door_closed"] = _profile.cost_door_closed;
	d["max_iterations"] = _profile.max_iterations;
	d["heuristic_weight"] = _profile.heuristic_weight;
	d["max_radius"] = _profile.max_radius;
	return d;
}

void VoxelPathfinder::begin_query() {
	_chunk_cache.clear();
	_baked_lib_cached = _library.is_valid() ? &_library->get_baked_data() : nullptr;
	if (_data != nullptr) {
		_block_size_po2 = static_cast<int>(_data->get_block_size_po2());
		_block_size_mask = static_cast<int>(_data->get_block_size()) - 1;
	}
}

const VoxelPathfinder::CachedChunk &VoxelPathfinder::get_chunk_cached(Vector3i bpos) {
	auto it = _chunk_cache.find(bpos);
	if (it != _chunk_cache.end()) {
		return it->second;
	}

	CachedChunk cc;
	if (_data != nullptr) {
		SpatialLock3D::Read srlock(_data->get_spatial_lock(0), BoxBounds3i::from_position(bpos));
		cc.voxels = _data->try_get_block_voxels(bpos);
		if (cc.voxels != nullptr) {
			cc.loaded = true;
			const VoxelBuffer &vb = *cc.voxels;
			cc.size = vb.get_size();
			cc.uses_palette = vb.has_block_palette();
			if (cc.uses_palette) {
				const StdVector<VoxelBuffer::PaletteEntry> &pal = vb.get_block_palette();
				cc.palette_lut.resize(pal.size());
				if (!pal.empty()) {
					cc.palette_lut[0] = 0;
				}
				for (size_t i = 1; i < pal.size(); ++i) {
					const VoxelBuffer::PaletteEntry &e = pal[i];
					if (e.name.empty()) {
						cc.palette_lut[i] = e.legacy_id;
					} else if (_baked_lib_cached != nullptr) {
						auto mit = _baked_lib_cached->model_index_by_name.find(e.name);
						cc.palette_lut[i] = (mit != _baked_lib_cached->model_index_by_name.end()) ? mit->second : 0;
					} else {
						cc.palette_lut[i] = 0;
					}
				}
			}

			cc.types_uniform = (vb.get_channel_compression(VoxelBuffer::CHANNEL_TYPE) == VoxelBuffer::COMPRESSION_UNIFORM);
			if (cc.types_uniform) {
				cc.uniform_type = static_cast<uint32_t>(vb.get_voxel(0, 0, 0, VoxelBuffer::CHANNEL_TYPE));
			} else {
				const VoxelBuffer::Depth depth = vb.get_channel_depth(VoxelBuffer::CHANNEL_TYPE);
				if (depth == VoxelBuffer::DEPTH_8_BIT) {
					vb.get_channel_data_read_only(VoxelBuffer::CHANNEL_TYPE, cc.types_8);
				} else if (depth == VoxelBuffer::DEPTH_16_BIT) {
					vb.get_channel_data_read_only(VoxelBuffer::CHANNEL_TYPE, cc.types_16);
				} else if (depth == VoxelBuffer::DEPTH_32_BIT) {
					vb.get_channel_data_read_only(VoxelBuffer::CHANNEL_TYPE, cc.types_32);
				}
			}

			cc.vars_uniform = (vb.get_channel_compression(VoxelBuffer::CHANNEL_VARIANT) == VoxelBuffer::COMPRESSION_UNIFORM);
			if (cc.vars_uniform) {
				cc.uniform_var = static_cast<uint8_t>(vb.get_voxel(0, 0, 0, VoxelBuffer::CHANNEL_VARIANT));
			} else if (vb.get_channel_depth(VoxelBuffer::CHANNEL_VARIANT) == VoxelBuffer::DEPTH_8_BIT) {
				vb.get_channel_data_read_only(VoxelBuffer::CHANNEL_VARIANT, cc.vars_8);
			}
		}
	}

	auto inserted = _chunk_cache.emplace(bpos, std::move(cc));
	return inserted.first->second;
}

VoxelPathfinder::BlockCategory VoxelPathfinder::classify_model(
		uint32_t model_id,
		uint8_t variant_id,
		const blocky::BakedLibrary *lib
) const {
	// 1. Explicit per-ID override
	auto it = _category_by_id.find(model_id);
	if (it != _category_by_id.end()) {
		return static_cast<BlockCategory>(it->second);
	}

	if (model_id == 0) {
		return BLOCK_PASSABLE;
	}

	if (lib != nullptr && lib->has_model(model_id)) {
		const blocky::BakedModel &model = lib->get_model(model_id, variant_id);

		// 2. tags_mask classification rules (highest priority categories checked in order)
		const uint32_t tags = model.tags_mask;
		if (tags != 0) {
			static const BlockCategory kTagPriority[7] = {
				BLOCK_HAZARD,
				BLOCK_LIQUID,
				BLOCK_OBSTACLE,
				BLOCK_DOOR_CLOSED,
				BLOCK_DOOR_OPEN,
				BLOCK_STEP_HALF,
				BLOCK_PASSABLE
			};
			for (BlockCategory c : kTagPriority) {
				if ((tags & _category_tags_masks[c]) != 0) {
					return c;
				}
			}
			if ((tags & _category_tags_masks[BLOCK_SOLID]) != 0) {
				return BLOCK_SOLID;
			}
		}

		// 3. Automatic fallback from baked model geometry/properties
		if (model.empty) {
			return BLOCK_PASSABLE;
		}
		if (model.fluid_index != blocky::NULL_FLUID_INDEX) {
			return BLOCK_LIQUID;
		}
		if (model.box_collision_mask == 0 || model.box_collision_aabbs.empty()) {
			return BLOCK_PASSABLE;
		}
		float max_y = 0.0f;
		for (const AABB &aabb : model.box_collision_aabbs) {
			const float top = aabb.position.y + aabb.size.y;
			if (top > max_y) {
				max_y = top;
			}
		}
		if (max_y > 1.05f) {
			return BLOCK_OBSTACLE;
		}
		if (max_y <= 0.55f) {
			return BLOCK_STEP_HALF;
		}
		return BLOCK_SOLID;
	}

	return BLOCK_SOLID;
}

VoxelPathfinder::BlockCategory VoxelPathfinder::sample_category(Vector3i pos) {
	const Vector3i bpos(pos.x >> _block_size_po2, pos.y >> _block_size_po2, pos.z >> _block_size_po2);
	const CachedChunk &cc = get_chunk_cached(bpos);
	if (!cc.loaded) {
		return BLOCK_UNLOADED;
	}

	const int lx = pos.x & _block_size_mask;
	const int ly = pos.y & _block_size_mask;
	const int lz = pos.z & _block_size_mask;
	const unsigned int idx = Vector3iUtil::get_zxy_index(lx, ly, lz, cc.size.x, cc.size.y);

	uint32_t raw_type = cc.uniform_type;
	if (!cc.types_uniform) {
		if (cc.types_16.data() != nullptr) {
			raw_type = cc.types_16[idx];
		} else if (cc.types_8.data() != nullptr) {
			raw_type = cc.types_8[idx];
		} else if (cc.types_32.data() != nullptr) {
			raw_type = cc.types_32[idx];
		}
	}

	// Name overrides checked before resolving via library ID (so named blocks always match even if IDs shift)
	if (cc.uses_palette && !_category_by_name.empty()) {
		const StdVector<VoxelBuffer::PaletteEntry> &pal = cc.voxels->get_block_palette();
		if (raw_type < pal.size() && !pal[raw_type].name.empty()) {
			auto nit = _category_by_name.find(pal[raw_type].name);
			if (nit != _category_by_name.end()) {
				return static_cast<BlockCategory>(nit->second);
			}
		}
	}

	uint32_t model_id = raw_type;
	if (cc.uses_palette) {
		model_id = (raw_type < cc.palette_lut.size()) ? cc.palette_lut[raw_type] : 0;
	}

	uint8_t variant_id = 0;
	if (_baked_lib_cached != nullptr && _baked_lib_cached->has_model(model_id) &&
		_baked_lib_cached->models[model_id].has_variants) {
		if (cc.vars_uniform) {
			variant_id = cc.uniform_var;
		} else if (cc.vars_8.data() != nullptr) {
			variant_id = cc.vars_8[idx];
		} else {
			variant_id = static_cast<uint8_t>(cc.voxels->get_voxel(lx, ly, lz, VoxelBuffer::CHANNEL_VARIANT));
		}
	}

	return classify_model(model_id, variant_id, _baked_lib_cached);
}

bool VoxelPathfinder::is_cell_passable(
		Vector3i pos,
		float &out_extra_cost,
		bool &out_is_liquid,
		bool &out_is_hazard
) {
	out_extra_cost = 0.0f;
	out_is_liquid = false;
	out_is_hazard = false;

	const BlockCategory cat = sample_category(pos);
	switch (cat) {
		case BLOCK_PASSABLE:
		case BLOCK_DOOR_OPEN:
			return true;
		case BLOCK_STEP_HALF:
			// Agent can walk onto/through half-height step cells smoothly
			return true;
		case BLOCK_DOOR_CLOSED:
			if (!_profile.can_open_doors) {
				return false;
			}
			out_extra_cost = _profile.cost_door_closed;
			return true;
		case BLOCK_LIQUID:
			out_is_liquid = true;
			if (!_profile.can_swim && _profile.avoid_water) {
				return false;
			}
			out_extra_cost = _profile.cost_liquid;
			return true;
		case BLOCK_HAZARD:
			out_is_hazard = true;
			if (_profile.avoid_hazards) {
				return false;
			}
			out_extra_cost = _profile.cost_hazard;
			return true;
		case BLOCK_SOLID:
		case BLOCK_OBSTACLE:
		case BLOCK_UNLOADED:
		default:
			return false;
	}
}

bool VoxelPathfinder::is_footprint_clear(Vector3i anchor, int height, float &out_extra_cost) {
	out_extra_cost = 0.0f;
	const int w = _profile.width;
	for (int dz = 0; dz < w; ++dz) {
		for (int dx = 0; dx < w; ++dx) {
			for (int dy = 0; dy < height; ++dy) {
				float cell_cost = 0.0f;
				bool is_liq = false;
				bool is_haz = false;
				if (!is_cell_passable(Vector3i(anchor.x + dx, anchor.y + dy, anchor.z + dz), cell_cost, is_liq, is_haz)) {
					return false;
				}
				if (cell_cost > out_extra_cost) {
					out_extra_cost = cell_cost;
				}
			}
		}
	}
	return true;
}

bool VoxelPathfinder::is_standable_internal(Vector3i anchor, float &out_extra_cost, bool &out_on_half_step) {
	out_extra_cost = 0.0f;
	out_on_half_step = false;

	if (!is_footprint_clear(anchor, _profile.height, out_extra_cost)) {
		return false;
	}

	const int w = _profile.width;
	bool has_support = false;
	for (int dz = 0; dz < w; ++dz) {
		for (int dx = 0; dx < w; ++dx) {
			const BlockCategory below = sample_category(Vector3i(anchor.x + dx, anchor.y - 1, anchor.z + dz));
			if (below == BLOCK_UNLOADED) {
				return false;
			}
			if (below == BLOCK_HAZARD && _profile.avoid_hazards) {
				return false;
			}
			if (is_solid_support(below, _profile.can_swim)) {
				has_support = true;
				if (below == BLOCK_STEP_HALF) {
					out_on_half_step = true;
				} else if (below == BLOCK_LIQUID && _profile.can_swim) {
					out_extra_cost = math::max(out_extra_cost, _profile.cost_liquid);
				}
			}
		}
	}
	return has_support;
}

bool VoxelPathfinder::can_step_to(Vector3i cur, Vector3i next, float &out_move_cost) {
	const int dx = next.x - cur.x;
	const int dy = next.y - cur.y;
	const int dz = next.z - cur.z;
	const bool is_diag = (dx != 0 && dz != 0);

	// Diagonal anti-corner-cutting check
	if (is_diag) {
		const int check_y = math::max(cur.y, next.y);
		float dummy = 0.0f;
		if (!is_footprint_clear(Vector3i(cur.x + dx, check_y, cur.z), _profile.height, dummy)) {
			return false;
		}
		if (!is_footprint_clear(Vector3i(cur.x, check_y, cur.z + dz), _profile.height, dummy)) {
			return false;
		}
	}

	// Headroom check when stepping up (prevent hitting ceiling in current cell)
	if (dy > 0) {
		const int w = _profile.width;
		for (int fz = 0; fz < w; ++fz) {
			for (int fx = 0; fx < w; ++fx) {
				for (int ky = 0; ky < dy; ++ky) {
					float c = 0.0f;
					bool l = false, h = false;
					if (!is_cell_passable(Vector3i(cur.x + fx, cur.y + _profile.height + ky, cur.z + fz), c, l, h)) {
						return false;
					}
				}
			}
		}
	}

	// Entry clearance check when dropping down (prevent passing through overhangs/lintels)
	if (dy < 0) {
		const int w = _profile.width;
		const int drop = -dy;
		for (int fz = 0; fz < w; ++fz) {
			for (int fx = 0; fx < w; ++fx) {
				for (int ky = 0; ky < drop; ++ky) {
					float c = 0.0f;
					bool l = false, h = false;
					if (!is_cell_passable(Vector3i(next.x + fx, next.y + _profile.height + ky, next.z + fz), c, l, h)) {
						return false;
					}
				}
			}
		}
	}

	float extra_cost = 0.0f;
	bool on_half_step = false;
	if (!is_standable_internal(next, extra_cost, on_half_step)) {
		return false;
	}

	float move_cost = is_diag ? _profile.cost_diagonal : _profile.cost_straight;
	if (dy > 0) {
		// Smooth transition onto half-steps / stairs avoids jump penalty
		if (!(dy == 1 && on_half_step)) {
			move_cost += _profile.cost_step_up * static_cast<float>(dy);
		}
	} else if (dy < 0) {
		const int drop = -dy;
		move_cost += _profile.cost_drop_base + _profile.cost_drop_per_block * static_cast<float>(drop - 1);
	}
	out_move_cost = move_cost + extra_cost;
	return true;
}

bool VoxelPathfinder::has_unblocked_snap_line(Vector3i from, Vector3i to) {
	if (from == to) {
		return true;
	}
	// Allow tiny vertical adjustment directly in place (e.g. slightly inside a slab/ground)
	if (from.x == to.x && from.z == to.z && Math::abs(to.y - from.y) <= 1) {
		return true;
	}

	// Check footprint center line between from and to using Amanatides-Woo DDA
	// (no snapping through thin fences, walls, or closed doors!)
	const float half_w = static_cast<float>(_profile.width) * 0.5f;
	const Vector3 p0(from.x + half_w, from.y + 0.5f, from.z + half_w);
	const Vector3 p1(to.x + half_w, to.y + 0.5f, to.z + half_w);
	const Vector3 delta = p1 - p0;

	Vector3i cur = from;
	const int step_x = (delta.x > 0.0f) ? 1 : ((delta.x < 0.0f) ? -1 : 0);
	const int step_y = (delta.y > 0.0f) ? 1 : ((delta.y < 0.0f) ? -1 : 0);
	const int step_z = (delta.z > 0.0f) ? 1 : ((delta.z < 0.0f) ? -1 : 0);

	constexpr float INF = 1e30f;
	const float t_delta_x = (step_x != 0) ? Math::abs(1.0f / delta.x) : INF;
	const float t_delta_y = (step_y != 0) ? Math::abs(1.0f / delta.y) : INF;
	const float t_delta_z = (step_z != 0) ? Math::abs(1.0f / delta.z) : INF;

	float t_max_x = (step_x != 0) ? (0.5f * t_delta_x) : INF;
	float t_max_y = (step_y != 0) ? (0.5f * t_delta_y) : INF;
	float t_max_z = (step_z != 0) ? (0.5f * t_delta_z) : INF;

	auto is_barrier_at = [&](Vector3i cell) -> bool {
		const BlockCategory cat = sample_category(cell);
		return cat == BLOCK_SOLID || cat == BLOCK_OBSTACLE || cat == BLOCK_UNLOADED ||
				(cat == BLOCK_DOOR_CLOSED && !_profile.can_open_doors);
	};

	const int max_steps = Math::abs(to.x - from.x) + Math::abs(to.y - from.y) + Math::abs(to.z - from.z) + 2;
	for (int s = 0; s < max_steps; ++s) {
		if (cur != from) {
			const int w = _profile.width;
			for (int dz = 0; dz < w; ++dz) {
				for (int dx = 0; dx < w; ++dx) {
					if (is_barrier_at(Vector3i(cur.x + dx, cur.y, cur.z + dz))) {
						return false;
					}
				}
			}
		}
		if (cur == to) {
			return true;
		}
		const float tie_eps = 1e-4f;
		const Vector3i prev = cur;
		if (t_max_x < t_max_y - tie_eps) {
			if (Math::abs(t_max_x - t_max_z) <= tie_eps && step_x != 0 && step_z != 0) {
				// Diagonal tie: reject if either side cell is a barrier
				if (is_barrier_at(Vector3i(prev.x + step_x, prev.y, prev.z)) ||
					is_barrier_at(Vector3i(prev.x, prev.y, prev.z + step_z))) {
					return false;
				}
				cur.x += step_x;
				cur.z += step_z;
				t_max_x += t_delta_x;
				t_max_z += t_delta_z;
			} else if (t_max_x < t_max_z) {
				cur.x += step_x;
				t_max_x += t_delta_x;
			} else {
				cur.z += step_z;
				t_max_z += t_delta_z;
			}
		} else {
			if (t_max_y < t_max_z) {
				cur.y += step_y;
				t_max_y += t_delta_y;
			} else {
				cur.z += step_z;
				t_max_z += t_delta_z;
			}
		}
	}
	return false;
}

bool VoxelPathfinder::find_nearest_standable(Vector3i pos, int radius, Vector3i &out_pos, bool block_across_walls) {
	float dummy_cost = 0.0f;
	bool dummy_half = false;
	if (is_standable_internal(pos, dummy_cost, dummy_half)) {
		out_pos = pos;
		return true;
	}

	for (int r = 1; r <= radius; ++r) {
		for (int dy = -r; dy <= r; ++dy) {
			for (int dz = -r; dz <= r; ++dz) {
				for (int dx = -r; dx <= r; ++dx) {
					if (math::max(math::max(Math::abs(dx), Math::abs(dy)), Math::abs(dz)) != r) {
						continue;
					}
					const Vector3i cand(pos.x + dx, pos.y + dy, pos.z + dz);
					if (is_standable_internal(cand, dummy_cost, dummy_half)) {
						if (!block_across_walls || has_unblocked_snap_line(pos, cand)) {
							out_pos = cand;
							return true;
						}
					}
				}
			}
		}
	}
	return false;
}

Vector3i VoxelPathfinder::find_ground(Vector3i pos, int max_down, int max_up) {
	if (!is_ready()) {
		return pos;
	}
	begin_query();

	float dummy_cost = 0.0f;
	bool dummy_half = false;
	if (is_standable_internal(pos, dummy_cost, dummy_half)) {
		return pos;
	}

	// Search slightly upward first (if spawned slightly inside ground/slab)
	for (int dy = 1; dy <= max_up; ++dy) {
		const Vector3i cand(pos.x, pos.y + dy, pos.z);
		if (is_standable_internal(cand, dummy_cost, dummy_half)) {
			return cand;
		}
	}
	// Then search downward
	for (int dy = 1; dy <= max_down; ++dy) {
		const Vector3i cand(pos.x, pos.y - dy, pos.z);
		if (is_standable_internal(cand, dummy_cost, dummy_half)) {
			return cand;
		}
	}
	return pos;
}

bool VoxelPathfinder::is_standable(Vector3i pos) {
	if (!is_ready()) {
		return false;
	}
	begin_query();
	float dummy_cost = 0.0f;
	bool dummy_half = false;
	return is_standable_internal(pos, dummy_cost, dummy_half);
}

int VoxelPathfinder::get_block_category_at(Vector3i pos) {
	if (!is_ready()) {
		return BLOCK_UNLOADED;
	}
	begin_query();
	return static_cast<int>(sample_category(pos));
}

bool VoxelPathfinder::check_line_clear(Vector3i from, Vector3i to) {
	// 3D Amanatides-Woo DDA grid traversal with strict diagonal anti-corner-cutting
	const Vector3 p0(from.x + 0.5f, from.y + 0.5f, from.z + 0.5f);
	const Vector3 p1(to.x + 0.5f, to.y + 0.5f, to.z + 0.5f);
	const Vector3 delta = p1 - p0;

	Vector3i cur = from;
	const int step_x = (delta.x > 0.0f) ? 1 : ((delta.x < 0.0f) ? -1 : 0);
	const int step_y = (delta.y > 0.0f) ? 1 : ((delta.y < 0.0f) ? -1 : 0);
	const int step_z = (delta.z > 0.0f) ? 1 : ((delta.z < 0.0f) ? -1 : 0);

	constexpr float INF = 1e30f;
	constexpr float TIE_EPS = 1e-4f;
	const float t_delta_x = (step_x != 0) ? Math::abs(1.0f / delta.x) : INF;
	const float t_delta_y = (step_y != 0) ? Math::abs(1.0f / delta.y) : INF;
	const float t_delta_z = (step_z != 0) ? Math::abs(1.0f / delta.z) : INF;

	float t_max_x = (step_x != 0) ? (0.5f * t_delta_x) : INF;
	float t_max_y = (step_y != 0) ? (0.5f * t_delta_y) : INF;
	float t_max_z = (step_z != 0) ? (0.5f * t_delta_z) : INF;

	const int max_steps = Math::abs(to.x - from.x) + Math::abs(to.y - from.y) + Math::abs(to.z - from.z) + 2;
	for (int s = 0; s < max_steps; ++s) {
		float dummy_cost = 0.0f;
		bool dummy_half = false;
		if (!is_footprint_clear(cur, _profile.height, dummy_cost)) {
			return false;
		}
		if (!is_standable_internal(cur, dummy_cost, dummy_half)) {
			return false;
		}
		if (cur == to) {
			return true;
		}

		const Vector3i prev = cur;
		bool stepped_x = false;
		bool stepped_z = false;
		bool stepped_y = false;

		if (t_max_x < t_max_y - TIE_EPS) {
			if (Math::abs(t_max_x - t_max_z) <= TIE_EPS && step_x != 0 && step_z != 0) {
				stepped_x = true;
				stepped_z = true;
			} else if (t_max_x < t_max_z) {
				stepped_x = true;
			} else {
				stepped_z = true;
			}
		} else {
			if (Math::abs(t_max_y - t_max_z) <= TIE_EPS && step_y != 0 && step_z != 0) {
				stepped_y = true;
				stepped_z = true;
			} else if (t_max_y < t_max_z) {
				stepped_y = true;
			} else {
				stepped_z = true;
			}
		}

		if (stepped_x) {
			cur.x += step_x;
			t_max_x += t_delta_x;
		}
		if (stepped_y) {
			cur.y += step_y;
			t_max_y += t_delta_y;
		}
		if (stepped_z) {
			cur.z += step_z;
			t_max_z += t_delta_z;
		}

		// Anti-corner-cutting check for any diagonal step (exact or near-tie)
		const int check_y = math::max(prev.y, cur.y);
		if (cur.x != prev.x && cur.z != prev.z) {
			if (!is_footprint_clear(Vector3i(cur.x, check_y, prev.z), _profile.height, dummy_cost) ||
				!is_footprint_clear(Vector3i(prev.x, check_y, cur.z), _profile.height, dummy_cost)) {
				return false;
			}
		} else if ((stepped_x || stepped_z) && Math::abs(t_max_x - t_max_z) <= TIE_EPS && step_x != 0 && step_z != 0) {
			// Guard near-corner grazes when t_max_x and t_max_z converge at a fence post
			if (!is_footprint_clear(Vector3i(prev.x + step_x, check_y, prev.z), _profile.height, dummy_cost) ||
				!is_footprint_clear(Vector3i(prev.x, check_y, prev.z + step_z), _profile.height, dummy_cost)) {
				return false;
			}
		}

		// Ensure the step itself respects headroom/overhang/diagonal rules
		float move_cost = 0.0f;
		if (!can_step_to(prev, cur, move_cost)) {
			return false;
		}
	}
	return false;
}

bool VoxelPathfinder::raycast_visibility(Vector3i from, Vector3i to) {
	if (!is_ready()) {
		return false;
	}
	begin_query();

	// Pure 3D Amanatides-Woo DDA visibility ray (checks single-cell line-of-sight)
	const Vector3 p0(from.x + 0.5f, from.y + 0.5f, from.z + 0.5f);
	const Vector3 p1(to.x + 0.5f, to.y + 0.5f, to.z + 0.5f);
	const Vector3 delta = p1 - p0;

	Vector3i cur = from;
	const int step_x = (delta.x > 0.0f) ? 1 : ((delta.x < 0.0f) ? -1 : 0);
	const int step_y = (delta.y > 0.0f) ? 1 : ((delta.y < 0.0f) ? -1 : 0);
	const int step_z = (delta.z > 0.0f) ? 1 : ((delta.z < 0.0f) ? -1 : 0);

	constexpr float INF = 1e30f;
	const float t_delta_x = (step_x != 0) ? Math::abs(1.0f / delta.x) : INF;
	const float t_delta_y = (step_y != 0) ? Math::abs(1.0f / delta.y) : INF;
	const float t_delta_z = (step_z != 0) ? Math::abs(1.0f / delta.z) : INF;

	float t_max_x = (step_x != 0) ? (0.5f * t_delta_x) : INF;
	float t_max_y = (step_y != 0) ? (0.5f * t_delta_y) : INF;
	float t_max_z = (step_z != 0) ? (0.5f * t_delta_z) : INF;

	const int max_steps = Math::abs(to.x - from.x) + Math::abs(to.y - from.y) + Math::abs(to.z - from.z) + 2;
	for (int s = 0; s < max_steps; ++s) {
		if (cur != from) {
			const BlockCategory cat = sample_category(cur);
			if (cat == BLOCK_SOLID || cat == BLOCK_OBSTACLE || cat == BLOCK_DOOR_CLOSED || cat == BLOCK_UNLOADED) {
				return false;
			}
		}
		if (cur == to) {
			return true;
		}
		if (t_max_x < t_max_y) {
			if (t_max_x < t_max_z) {
				cur.x += step_x;
				t_max_x += t_delta_x;
			} else {
				cur.z += step_z;
				t_max_z += t_delta_z;
			}
		} else {
			if (t_max_y < t_max_z) {
				cur.y += step_y;
				t_max_y += t_delta_y;
			} else {
				cur.z += step_z;
				t_max_z += t_delta_z;
			}
		}
	}
	return false;
}

void VoxelPathfinder::reset_node_map(size_t min_capacity) {
	if (_node_map.size() < min_capacity) {
		size_t cap = 1024;
		while (cap < min_capacity) {
			cap <<= 1;
		}
		_node_map.assign(cap, MapSlot{ Vector3i(), 0, 0 });
		_node_map_mask = cap - 1;
		_map_stamp = 1;
	} else {
		_map_stamp++;
		if (_map_stamp == 0) {
			for (MapSlot &slot : _node_map) {
				slot.stamp = 0;
			}
			_map_stamp = 1;
		}
	}
}

uint32_t *VoxelPathfinder::find_or_insert_node(Vector3i pos, bool &out_inserted) {
	size_t idx = hash_vec3i(pos) & _node_map_mask;
	for (size_t probe = 0; probe <= _node_map_mask; ++probe) {
		MapSlot &slot = _node_map[idx];
		if (slot.stamp != _map_stamp) {
			slot.key = pos;
			slot.stamp = _map_stamp;
			out_inserted = true;
			return &slot.node_idx;
		}
		if (slot.key == pos) {
			out_inserted = false;
			return &slot.node_idx;
		}
		idx = (idx + 1) & _node_map_mask;
	}
	out_inserted = false;
	return nullptr;
}

void VoxelPathfinder::heap_push(HeapEntry entry) {
	_heap.push_back(entry);
	size_t i = _heap.size() - 1;
	while (i > 0) {
		const size_t parent = (i - 1) >> 1;
		if (_heap[parent].f <= _heap[i].f) {
			break;
		}
		std::swap(_heap[parent], _heap[i]);
		i = parent;
	}
}

VoxelPathfinder::HeapEntry VoxelPathfinder::heap_pop() {
	HeapEntry top = _heap[0];
	const HeapEntry last = _heap.back();
	_heap.pop_back();
	if (!_heap.empty()) {
		_heap[0] = last;
		size_t i = 0;
		const size_t n = _heap.size();
		while (true) {
			const size_t left = (i << 1) + 1;
			const size_t right = left + 1;
			size_t smallest = i;
			if (left < n && _heap[left].f < _heap[smallest].f) {
				smallest = left;
			}
			if (right < n && _heap[right].f < _heap[smallest].f) {
				smallest = right;
			}
			if (smallest == i) {
				break;
			}
			std::swap(_heap[i], _heap[smallest]);
			i = smallest;
		}
	}
	return top;
}

bool VoxelPathfinder::run_astar(Vector3i start, Vector3i target, StdVector<Vector3i> &out_path) {
	ZN_PROFILE_SCOPE();
	out_path.clear();
	_last_reached = false;
	_last_partial = false;
	_last_iterations = 0;
	_last_visited_count = 0;

	if (!is_ready()) {
		return false;
	}

	begin_query();

	// Snap start to ground if needed
	Vector3i actual_start = start;
	if (!find_nearest_standable(start, 2, actual_start)) {
		actual_start = find_ground(start, 4, 2);
		float dc = 0.0f;
		bool dh = false;
		if (!is_standable_internal(actual_start, dc, dh)) {
			return false;
		}
	}

	// Clamp target to max_radius around actual_start
	const int r = _profile.max_radius;
	Vector3i clamped_target(
			math::clamp(target.x, actual_start.x - r, actual_start.x + r),
			math::clamp(target.y, actual_start.y - r, actual_start.y + r),
			math::clamp(target.z, actual_start.z - r, actual_start.z + r)
	);
	Vector3i actual_target = clamped_target;
	if (!find_nearest_standable(clamped_target, 3, actual_target)) {
		actual_target = clamped_target;
	}

	if (actual_start == actual_target) {
		out_path.push_back(actual_start);
		_last_reached = true;
		return true;
	}

	// Prepare arena structures (sized generously so probing stays fast)
	const size_t expected_nodes = static_cast<size_t>(_profile.max_iterations) * 4;
	reset_node_map(expected_nodes * 2);
	_nodes.clear();
	_nodes.reserve(math::min(expected_nodes, size_t(65536)));
	_heap.clear();

	const float start_h = octile_heuristic_3d(actual_start, actual_target, _profile.allow_diagonal);
	const float h_weight = _profile.heuristic_weight;
	const float start_f = start_h * h_weight;
	_nodes.push_back(SearchNode{ actual_start, 0.0f, start_f, UINT32_MAX, false });
	bool inserted = false;
	uint32_t *slot = find_or_insert_node(actual_start, inserted);
	if (slot == nullptr) {
		return false;
	}
	*slot = 0;
	heap_push(HeapEntry{ start_f, 0 });

	uint32_t best_idx = 0;
	float best_h = start_h;

	static const int kDirX[8] = { 1, -1, 0, 0, 1, 1, -1, -1 };
	static const int kDirZ[8] = { 0, 0, 1, -1, 1, -1, 1, -1 };
	const int dir_count = _profile.allow_diagonal ? 8 : 4;

	bool found_target = false;
	uint32_t goal_idx = 0;

	while (!_heap.empty() && _last_iterations < _profile.max_iterations) {
		const HeapEntry top = heap_pop();
		const uint32_t cur_idx = top.node_idx;
		if (_nodes[cur_idx].closed) {
			continue;
		}
		_nodes[cur_idx].closed = true;
		_last_iterations++;

		const Vector3i cur_pos = _nodes[cur_idx].pos;
		const float cur_g = _nodes[cur_idx].g;

		if (cur_pos == actual_target) {
			found_target = true;
			goal_idx = cur_idx;
			break;
		}

		const float cur_h = octile_heuristic_3d(cur_pos, actual_target, _profile.allow_diagonal);
		if (cur_h < best_h || (Math::abs(cur_h - best_h) < 0.001f && cur_g < _nodes[best_idx].g)) {
			best_h = cur_h;
			best_idx = cur_idx;
		}

		for (int d = 0; d < dir_count; ++d) {
			const int nx = cur_pos.x + kDirX[d];
			const int nz = cur_pos.z + kDirZ[d];

			if (Math::abs(nx - actual_start.x) > r || Math::abs(nz - actual_start.z) > r) {
				continue;
			}

			for (int dy = -_profile.max_drop_down; dy <= _profile.max_step_up; ++dy) {
				const int ny = cur_pos.y + dy;
				if (Math::abs(ny - actual_start.y) > r) {
					continue;
				}
				const Vector3i next_pos(nx, ny, nz);

				// Check if already closed before doing expensive transition checks
				bool n_inserted = false;
				uint32_t *n_slot = find_or_insert_node(next_pos, n_inserted);
				if (n_slot == nullptr) {
					continue;
				}
				if (!n_inserted && _nodes[*n_slot].closed) {
					continue;
				}

				float move_cost = 0.0f;
				if (!can_step_to(cur_pos, next_pos, move_cost)) {
					if (n_inserted) {
						// Only permanently close next_pos if the cell itself is unstandable.
						// Do NOT poison a valid doorway/corner anchor just because a diagonal step into it was blocked!
						float sc = 0.0f;
						bool sh = false;
						if (!is_standable_internal(next_pos, sc, sh)) {
							const uint32_t dead_idx = static_cast<uint32_t>(_nodes.size());
							_nodes.push_back(SearchNode{ next_pos, 1e30f, 1e30f, UINT32_MAX, true });
							*n_slot = dead_idx;
						} else {
							// Revert map insertion so a valid cardinal neighbor can visit next_pos later
							_nodes.push_back(SearchNode{ next_pos, 1e30f, 1e30f, UINT32_MAX, false });
							*n_slot = static_cast<uint32_t>(_nodes.size()) - 1;
						}
					}
					continue;
				}

				const float new_g = cur_g + move_cost;
				const float h = octile_heuristic_3d(next_pos, actual_target, _profile.allow_diagonal);
				// Small tie-breaker favors nodes closer to goal when f values match (helps route around long walls)
				const float new_f = new_g + h * h_weight * 1.001f;
				if (n_inserted) {
					const uint32_t new_idx = static_cast<uint32_t>(_nodes.size());
					_nodes.push_back(SearchNode{ next_pos, new_g, new_f, cur_idx, false });
					*n_slot = new_idx;
					heap_push(HeapEntry{ new_f, new_idx });
				} else {
					const uint32_t existing_idx = *n_slot;
					if (new_g < _nodes[existing_idx].g) {
						_nodes[existing_idx].g = new_g;
						_nodes[existing_idx].f = new_f;
						_nodes[existing_idx].parent = cur_idx;
						heap_push(HeapEntry{ new_f, existing_idx });
					}
				}
			}
		}
	}

	_last_visited_count = static_cast<int>(_nodes.size());

	if (found_target) {
		_last_reached = (actual_target == target);
		_last_partial = !_last_reached;
	} else if (_profile.allow_partial_path && best_idx != 0) {
		_last_reached = false;
		_last_partial = true;
		goal_idx = best_idx;
	} else {
		return false;
	}

	uint32_t trace = goal_idx;
	while (trace != UINT32_MAX) {
		out_path.push_back(_nodes[trace].pos);
		trace = _nodes[trace].parent;
	}
	// Reverse path so start is first
	for (size_t i = 0, j = out_path.size() - 1; i < j; ++i, --j) {
		std::swap(out_path[i], out_path[j]);
	}

	return true;
}

void VoxelPathfinder::smooth_path_internal(const StdVector<Vector3i> &in_path, StdVector<Vector3i> &out_path) {
	out_path.clear();
	if (in_path.size() <= 2) {
		out_path = in_path;
		return;
	}

	size_t anchor = 0;
	out_path.push_back(in_path[anchor]);
	while (anchor + 1 < in_path.size()) {
		size_t farthest = anchor + 1;
		for (size_t probe = in_path.size() - 1; probe > anchor + 1; --probe) {
			const Vector3i a = in_path[anchor];
			const Vector3i b = in_path[probe];
			if (Math::abs(a.y - b.y) <= _profile.max_step_up && check_line_clear(a, b)) {
				farthest = probe;
				break;
			}
		}
		out_path.push_back(in_path[farthest]);
		anchor = farthest;
	}
}

TypedArray<Vector3i> VoxelPathfinder::smooth_path(const TypedArray<Vector3i> &path) {
	if (!is_ready() || path.size() <= 2) {
		return path;
	}
	begin_query();
	_tmp_path.clear();
	_tmp_path.reserve(path.size());
	for (int i = 0; i < path.size(); ++i) {
		_tmp_path.push_back(Vector3i(path[i]));
	}
	smooth_path_internal(_tmp_path, _tmp_smoothed);

	TypedArray<Vector3i> out;
	out.resize(_tmp_smoothed.size());
	for (size_t i = 0; i < _tmp_smoothed.size(); ++i) {
		out[i] = _tmp_smoothed[i];
	}
	return out;
}

TypedArray<Vector3i> VoxelPathfinder::find_path(Vector3i start, Vector3i target) {
	TypedArray<Vector3i> result;
	if (!run_astar(start, target, _tmp_path)) {
		return result;
	}
	const StdVector<Vector3i> *final_path = &_tmp_path;
	if (_profile.smooth_path && _tmp_path.size() > 2) {
		smooth_path_internal(_tmp_path, _tmp_smoothed);
		final_path = &_tmp_smoothed;
	}
	result.resize(final_path->size());
	for (size_t i = 0; i < final_path->size(); ++i) {
		result[i] = (*final_path)[i];
	}
	return result;
}

PackedVector3Array VoxelPathfinder::find_path_world(Vector3 start_world, Vector3 target_world) {
	// World positions represent the agent's center; convert to min-corner footprint anchor
	const float off = static_cast<float>(_profile.width) * 0.5f - 0.5f;
	const Vector3i s = math::floor_to_int(start_world - Vector3(off, 0.0f, off));
	const Vector3i t = math::floor_to_int(target_world - Vector3(off, 0.0f, off));
	PackedVector3Array result;
	if (!run_astar(s, t, _tmp_path)) {
		return result;
	}
	const StdVector<Vector3i> *final_path = &_tmp_path;
	if (_profile.smooth_path && _tmp_path.size() > 2) {
		smooth_path_internal(_tmp_path, _tmp_smoothed);
		final_path = &_tmp_smoothed;
	}
	result.resize(final_path->size());
	Vector3 *w = result.ptrw();
	const float half_w = static_cast<float>(_profile.width) * 0.5f;
	for (size_t i = 0; i < final_path->size(); ++i) {
		const Vector3i &p = (*final_path)[i];
		w[i] = Vector3(p.x + half_w, static_cast<float>(p.y), p.z + half_w);
	}
	return result;
}

Dictionary VoxelPathfinder::find_path_detailed(Vector3i start, Vector3i target) {
	Dictionary d;
	TypedArray<Vector3i> path = find_path(start, target);
	d["path"] = path;
	d["reached"] = _last_reached;
	d["partial"] = _last_partial;
	d["iterations"] = _last_iterations;
	d["visited_count"] = _last_visited_count;
	return d;
}

void VoxelPathfinder::_bind_methods() {
	BIND_ENUM_CONSTANT(BLOCK_PASSABLE);
	BIND_ENUM_CONSTANT(BLOCK_SOLID);
	BIND_ENUM_CONSTANT(BLOCK_STEP_HALF);
	BIND_ENUM_CONSTANT(BLOCK_OBSTACLE);
	BIND_ENUM_CONSTANT(BLOCK_LIQUID);
	BIND_ENUM_CONSTANT(BLOCK_HAZARD);
	BIND_ENUM_CONSTANT(BLOCK_DOOR_OPEN);
	BIND_ENUM_CONSTANT(BLOCK_DOOR_CLOSED);
	BIND_ENUM_CONSTANT(BLOCK_UNLOADED);

	ClassDB::bind_method(D_METHOD("set_terrain", "terrain"), &VoxelPathfinder::set_terrain);
	ClassDB::bind_method(D_METHOD("setup", "terrain"), &VoxelPathfinder::set_terrain);
	ClassDB::bind_method(D_METHOD("is_ready"), &VoxelPathfinder::is_ready);

	ClassDB::bind_method(D_METHOD("set_block_category", "block_id", "category"), &VoxelPathfinder::set_block_category);
	ClassDB::bind_method(
			D_METHOD("set_block_category_by_name", "block_name", "category"),
			&VoxelPathfinder::set_block_category_by_name
	);
	ClassDB::bind_method(D_METHOD("clear_block_categories"), &VoxelPathfinder::clear_block_categories);
	ClassDB::bind_method(
			D_METHOD("set_category_tags_mask", "category", "tags_mask"), &VoxelPathfinder::set_category_tags_mask
	);
	ClassDB::bind_method(D_METHOD("get_category_tags_mask", "category"), &VoxelPathfinder::get_category_tags_mask);
	ClassDB::bind_method(D_METHOD("clear_category_tags_masks"), &VoxelPathfinder::clear_category_tags_masks);

	ClassDB::bind_method(D_METHOD("set_agent_profile", "profile"), &VoxelPathfinder::set_agent_profile);
	ClassDB::bind_method(D_METHOD("get_agent_profile"), &VoxelPathfinder::get_agent_profile);

	ClassDB::bind_method(D_METHOD("set_width", "width"), &VoxelPathfinder::set_width);
	ClassDB::bind_method(D_METHOD("get_width"), &VoxelPathfinder::get_width);
	ClassDB::bind_method(D_METHOD("set_height", "height"), &VoxelPathfinder::set_height);
	ClassDB::bind_method(D_METHOD("get_height"), &VoxelPathfinder::get_height);
	ClassDB::bind_method(D_METHOD("set_max_step_up", "step"), &VoxelPathfinder::set_max_step_up);
	ClassDB::bind_method(D_METHOD("get_max_step_up"), &VoxelPathfinder::get_max_step_up);
	ClassDB::bind_method(D_METHOD("set_max_drop_down", "drop"), &VoxelPathfinder::set_max_drop_down);
	ClassDB::bind_method(D_METHOD("get_max_drop_down"), &VoxelPathfinder::get_max_drop_down);
	ClassDB::bind_method(D_METHOD("set_can_swim", "enabled"), &VoxelPathfinder::set_can_swim);
	ClassDB::bind_method(D_METHOD("get_can_swim"), &VoxelPathfinder::get_can_swim);
	ClassDB::bind_method(D_METHOD("set_avoid_water", "enabled"), &VoxelPathfinder::set_avoid_water);
	ClassDB::bind_method(D_METHOD("get_avoid_water"), &VoxelPathfinder::get_avoid_water);
	ClassDB::bind_method(D_METHOD("set_avoid_hazards", "enabled"), &VoxelPathfinder::set_avoid_hazards);
	ClassDB::bind_method(D_METHOD("get_avoid_hazards"), &VoxelPathfinder::get_avoid_hazards);
	ClassDB::bind_method(D_METHOD("set_can_open_doors", "enabled"), &VoxelPathfinder::set_can_open_doors);
	ClassDB::bind_method(D_METHOD("get_can_open_doors"), &VoxelPathfinder::get_can_open_doors);
	ClassDB::bind_method(D_METHOD("set_allow_diagonal", "enabled"), &VoxelPathfinder::set_allow_diagonal);
	ClassDB::bind_method(D_METHOD("get_allow_diagonal"), &VoxelPathfinder::get_allow_diagonal);
	ClassDB::bind_method(D_METHOD("set_allow_partial_path", "enabled"), &VoxelPathfinder::set_allow_partial_path);
	ClassDB::bind_method(D_METHOD("get_allow_partial_path"), &VoxelPathfinder::get_allow_partial_path);
	ClassDB::bind_method(D_METHOD("set_smooth_path_enabled", "enabled"), &VoxelPathfinder::set_smooth_path_enabled);
	ClassDB::bind_method(D_METHOD("is_smooth_path_enabled"), &VoxelPathfinder::is_smooth_path_enabled);
	ClassDB::bind_method(D_METHOD("set_max_iterations", "max_iter"), &VoxelPathfinder::set_max_iterations);
	ClassDB::bind_method(D_METHOD("get_max_iterations"), &VoxelPathfinder::get_max_iterations);
	ClassDB::bind_method(D_METHOD("set_heuristic_weight", "weight"), &VoxelPathfinder::set_heuristic_weight);
	ClassDB::bind_method(D_METHOD("get_heuristic_weight"), &VoxelPathfinder::get_heuristic_weight);
	ClassDB::bind_method(D_METHOD("set_max_radius", "radius"), &VoxelPathfinder::set_max_radius);
	ClassDB::bind_method(D_METHOD("get_max_radius"), &VoxelPathfinder::get_max_radius);

	ClassDB::bind_method(D_METHOD("find_path", "start", "target"), &VoxelPathfinder::find_path);
	ClassDB::bind_method(D_METHOD("find_path_world", "start_world", "target_world"), &VoxelPathfinder::find_path_world);
	ClassDB::bind_method(D_METHOD("find_path_detailed", "start", "target"), &VoxelPathfinder::find_path_detailed);
	ClassDB::bind_method(
			D_METHOD("find_ground", "pos", "max_down", "max_up"),
			&VoxelPathfinder::find_ground,
			DEFVAL(8),
			DEFVAL(4)
	);
	ClassDB::bind_method(D_METHOD("is_standable", "pos"), &VoxelPathfinder::is_standable);
	ClassDB::bind_method(D_METHOD("get_block_category_at", "pos"), &VoxelPathfinder::get_block_category_at);
	ClassDB::bind_method(D_METHOD("raycast_visibility", "from", "to"), &VoxelPathfinder::raycast_visibility);
	ClassDB::bind_method(D_METHOD("smooth_path", "path"), &VoxelPathfinder::smooth_path);

	ClassDB::bind_method(D_METHOD("has_reached_target"), &VoxelPathfinder::has_reached_target);
	ClassDB::bind_method(D_METHOD("is_path_partial"), &VoxelPathfinder::is_path_partial);
	ClassDB::bind_method(D_METHOD("get_last_iterations"), &VoxelPathfinder::get_last_iterations);
	ClassDB::bind_method(D_METHOD("get_last_visited_count"), &VoxelPathfinder::get_last_visited_count);
}

} // namespace zylann::voxel
