#include "voxel_fluid_simulator.h"
#include "../meshers/blocky/voxel_mesher_blocky.h"
#include "../storage/voxel_buffer.h"
#include "../util/godot/core/class_db.h"
#include "../util/godot/core/string.h"
#include "../util/math/funcs.h"
#include "../util/profiling.h"
#include "fixed_lod/voxel_terrain.h"

namespace zylann::voxel {

namespace {

static const Vector3i kHorizDirs[4] = {
	Vector3i(1, 0, 0),
	Vector3i(-1, 0, 0),
	Vector3i(0, 0, 1),
	Vector3i(0, 0, -1)
};

static const Vector3i kAllDirs[6] = {
	Vector3i(0, -1, 0),
	Vector3i(0, 1, 0),
	Vector3i(1, 0, 0),
	Vector3i(-1, 0, 0),
	Vector3i(0, 0, 1),
	Vector3i(0, 0, -1)
};

} // namespace

void VoxelFluidSimulator::setup(Node *terrain_node) {
	if (terrain_node == nullptr) {
		_terrain = nullptr;
		_terrain_id = ObjectID();
		_data.reset();
		_library.unref();
		_baked_lib_cached = nullptr;
		return;
	}
	VoxelTerrain *terrain = Object::cast_to<VoxelTerrain>(terrain_node);
	ERR_FAIL_COND_MSG(terrain == nullptr, "VoxelFluidSimulator.setup expects a VoxelTerrain node");

	_terrain = terrain;
	_terrain_id = terrain->get_instance_id();
	_data = terrain->get_storage_shared();
	_library.unref();
	Ref<VoxelMesherBlocky> mesher = terrain->get_mesher();
	if (mesher.is_valid()) {
		_library = mesher->get_library();
	}
	if (_data != nullptr) {
		_block_size_po2 = static_cast<int>(_data->get_block_size_po2());
		_block_size_mask = static_cast<int>(_data->get_block_size()) - 1;
	}
}

bool VoxelFluidSimulator::is_ready() const {
	return _data != nullptr && !_fluids.empty();
}

int VoxelFluidSimulator::register_fluid(const Dictionary &cfg) {
	FluidState state;
	if (cfg.has("name")) {
		state.config.name = String(cfg["name"]);
	}
	if (cfg.has("source_id")) {
		state.config.source_id = static_cast<uint32_t>(int64_t(cfg["source_id"]));
	}
	if (cfg.has("level_ids")) {
		Array arr = cfg["level_ids"];
		ERR_FAIL_COND_V_MSG(
				arr.size() != 7,
				-1,
				"VoxelFluidSimulator.register_fluid: level_ids must contain exactly 7 entries (levels 1..7)"
		);
		for (int i = 0; i < 7; ++i) {
			state.config.level_ids[i] = static_cast<uint32_t>(int64_t(arr[i]));
		}
	}
	if (cfg.has("drop_level")) {
		state.config.drop_level = static_cast<uint8_t>(math::clamp(int(cfg["drop_level"]), 1, 8));
	}
	if (cfg.has("max_spread")) {
		state.config.max_spread = math::clamp(int(cfg["max_spread"]), 1, 7);
	}
	if (cfg.has("bfs_drop_distance")) {
		state.config.bfs_drop_distance = math::clamp(int(cfg["bfs_drop_distance"]), 0, 6);
	}
	if (cfg.has("tick_interval")) {
		state.config.tick_interval = math::max(float(cfg["tick_interval"]), 0.01f);
	} else if (cfg.has("tick_rate")) {
		const float rate = math::max(float(cfg["tick_rate"]), 0.1f);
		state.config.tick_interval = 1.0f / rate;
	}
	if (cfg.has("infinite_sources")) {
		state.config.infinite_sources = bool(cfg["infinite_sources"]);
	}
	if (cfg.has("flow_into_tags_mask")) {
		state.config.flow_into_tags_mask = static_cast<uint32_t>(int64_t(cfg["flow_into_tags_mask"]));
	} else if (cfg.has("flow_into_mask")) {
		state.config.flow_into_tags_mask = static_cast<uint32_t>(int64_t(cfg["flow_into_mask"]));
	}

	state.id_to_level[state.config.source_id] = 8;
	for (int i = 0; i < 7; ++i) {
		state.id_to_level[state.config.level_ids[i]] = static_cast<uint8_t>(i + 1);
	}

	const int idx = static_cast<int>(_fluids.size());
	_fluids.push_back(std::move(state));
	return idx;
}

int VoxelFluidSimulator::register_default_water() {
	Dictionary d;
	d["name"] = "water";
	d["source_id"] = 12;
	Array levels;
	levels.push_back(217);
	levels.push_back(218);
	levels.push_back(219);
	levels.push_back(220);
	levels.push_back(221);
	levels.push_back(222);
	levels.push_back(223);
	d["level_ids"] = levels;
	d["drop_level"] = 7;
	d["max_spread"] = 7;
	d["bfs_drop_distance"] = 5;
	d["tick_interval"] = 0.25f;
	d["infinite_sources"] = true;
	return register_fluid(d);
}

void VoxelFluidSimulator::clear_fluids() {
	_fluids.clear();
}

void VoxelFluidSimulator::add_washable_block_id(int block_id) {
	ERR_FAIL_COND(block_id <= 0);
	_washable_block_ids.insert(static_cast<uint32_t>(block_id));
}

void VoxelFluidSimulator::clear_washable_blocks() {
	_washable_block_ids.clear();
}

void VoxelFluidSimulator::set_max_updates_per_tick(int count) {
	_max_updates_per_tick = math::clamp(count, 1, 8192);
}

void VoxelFluidSimulator::enqueue_for_fluid(FluidState &fluid, Vector3i pos) {
	if (fluid.active_set.insert(pos).second) {
		fluid.active_queue.push_back(pos);
	}
}

void VoxelFluidSimulator::enqueue_neighbors(FluidState &fluid, Vector3i pos) {
	enqueue_for_fluid(fluid, pos);
	for (const Vector3i &d : kAllDirs) {
		enqueue_for_fluid(fluid, pos + d);
	}
}

void VoxelFluidSimulator::enqueue(Vector3i pos) {
	for (FluidState &fluid : _fluids) {
		enqueue_for_fluid(fluid, pos);
	}
}

void VoxelFluidSimulator::notify_block_changed(Vector3i pos) {
	for (FluidState &fluid : _fluids) {
		enqueue_neighbors(fluid, pos);
	}
}

void VoxelFluidSimulator::enqueue_area(AABB aabb) {
	if (!is_ready()) {
		return;
	}
	const Vector3i minp = math::floor_to_int(aabb.position);
	const Vector3i maxp = math::ceil_to_int(aabb.position + aabb.size);
	begin_step_cache();

	Vector3i p;
	for (p.z = minp.z; p.z < maxp.z; ++p.z) {
		for (p.y = minp.y; p.y < maxp.y; ++p.y) {
			for (p.x = minp.x; p.x < maxp.x; ++p.x) {
				uint32_t mid = 0;
				if (!read_voxel_model_id(p, mid) || mid == 0) {
					continue;
				}
				for (FluidState &fluid : _fluids) {
					if (get_level_for_id(fluid, mid) > 0) {
						enqueue_neighbors(fluid, p);
					}
				}
			}
		}
	}
	_chunk_cache.clear();
}

void VoxelFluidSimulator::clear() {
	for (FluidState &fluid : _fluids) {
		fluid.active_queue.clear();
		fluid.active_set.clear();
		fluid.timer = 0.0f;
	}
	_chunk_cache.clear();
	_washed_batch.clear();
}

int VoxelFluidSimulator::get_active_count() const {
	size_t total = 0;
	for (const FluidState &fluid : _fluids) {
		total += fluid.active_queue.size();
	}
	return static_cast<int>(total);
}

PackedVector3Array VoxelFluidSimulator::dump_active_positions() const {
	PackedVector3Array out;
	StdUnorderedSet<Vector3i> seen;
	for (const FluidState &fluid : _fluids) {
		for (const Vector3i &p : fluid.active_queue) {
			if (seen.insert(p).second) {
				out.push_back(Vector3(p.x, p.y, p.z));
			}
		}
	}
	return out;
}

void VoxelFluidSimulator::begin_step_cache() {
	_chunk_cache.clear();
	_baked_lib_cached = _library.is_valid() ? &_library->get_baked_data() : nullptr;
	if (_data != nullptr) {
		_block_size_po2 = static_cast<int>(_data->get_block_size_po2());
		_block_size_mask = static_cast<int>(_data->get_block_size()) - 1;
	}
}

VoxelFluidSimulator::CachedChunk *VoxelFluidSimulator::get_chunk(Vector3i bpos) {
	auto it = _chunk_cache.find(bpos);
	if (it != _chunk_cache.end()) {
		return &it->second;
	}

	CachedChunk cc;
	if (_data != nullptr) {
		SpatialLock3D::Read srlock(_data->get_spatial_lock(0), BoxBounds3i::from_position(bpos));
		cc.voxels = _data->try_get_block_voxels(bpos);
		if (cc.voxels != nullptr) {
			cc.loaded = true;
			cc.size = cc.voxels->get_size();
			cc.uses_palette = cc.voxels->has_block_palette();
			if (cc.uses_palette) {
				const StdVector<VoxelBuffer::PaletteEntry> &pal = cc.voxels->get_block_palette();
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
		}
	}

	auto inserted = _chunk_cache.emplace(bpos, std::move(cc));
	return &inserted.first->second;
}

bool VoxelFluidSimulator::read_voxel_model_id(Vector3i pos, uint32_t &out_model_id) {
	out_model_id = 0;
	if (_data == nullptr) {
		return false;
	}
	const Vector3i bpos(pos.x >> _block_size_po2, pos.y >> _block_size_po2, pos.z >> _block_size_po2);
	CachedChunk *cc = get_chunk(bpos);
	if (cc == nullptr || !cc->loaded) {
		return false;
	}
	const int lx = pos.x & _block_size_mask;
	const int ly = pos.y & _block_size_mask;
	const int lz = pos.z & _block_size_mask;
	const uint64_t raw = cc->voxels->get_voxel(lx, ly, lz, VoxelBuffer::CHANNEL_TYPE);
	if (cc->uses_palette) {
		out_model_id = (raw < cc->palette_lut.size()) ? cc->palette_lut[raw] : 0;
	} else {
		out_model_id = static_cast<uint32_t>(raw);
	}
	return true;
}

bool VoxelFluidSimulator::write_voxel_model_id(Vector3i pos, uint32_t model_id) {
	if (_data == nullptr) {
		return false;
	}
	const Vector3i bpos(pos.x >> _block_size_po2, pos.y >> _block_size_po2, pos.z >> _block_size_po2);
	CachedChunk *cc = get_chunk(bpos);
	if (cc == nullptr || !cc->loaded) {
		return false;
	}
	const int lx = pos.x & _block_size_mask;
	const int ly = pos.y & _block_size_mask;
	const int lz = pos.z & _block_size_mask;

	uint64_t write_val = model_id;
	if (cc->uses_palette) {
		if (model_id == 0) {
			write_val = 0;
		} else {
			VoxelBuffer::PaletteEntry entry;
			entry.legacy_id = model_id;
			write_val = cc->voxels->get_or_allocate_palette_entry(entry);
			if (write_val >= cc->palette_lut.size()) {
				cc->palette_lut.resize(static_cast<size_t>(write_val) + 1, 0);
			}
			cc->palette_lut[static_cast<size_t>(write_val)] = model_id;
		}
	}

	{
		SpatialLock3D::Write swlock(_data->get_spatial_lock(0), BoxBounds3i::from_position(bpos));
		cc->voxels->set_voxel(write_val, lx, ly, lz, VoxelBuffer::CHANNEL_TYPE);
		cc->voxels->set_voxel(0, lx, ly, lz, VoxelBuffer::CHANNEL_VARIANT);
	}

	const Vector3i lpos(lx, ly, lz);
	if (!cc->dirty) {
		cc->dirty = true;
		cc->dirty_local_box = Box3i(lpos, Vector3i(1, 1, 1));
	} else {
		cc->dirty_local_box.merge_with(Box3i(lpos, Vector3i(1, 1, 1)));
	}
	return true;
}

void VoxelFluidSimulator::flush_step_cache(StdVector<WashedEntry> &washed) {
	VoxelTerrain *terrain_ptr = (_terrain != nullptr && ObjectDB::get_instance(_terrain_id) != nullptr) ? _terrain : nullptr;

	for (auto &kv : _chunk_cache) {
		CachedChunk &cc = kv.second;
		if (!cc.loaded || !cc.dirty) {
			continue;
		}
		const Vector3i block_origin = kv.first << _block_size_po2;
		const Box3i world_box(block_origin + cc.dirty_local_box.position, cc.dirty_local_box.size);
		if (terrain_ptr != nullptr) {
			terrain_ptr->post_edit_area(world_box, true);
		} else if (_data != nullptr) {
			_data->mark_area_modified(world_box, nullptr, false);
		}
	}
	_chunk_cache.clear();

	if (!washed.empty()) {
		Array items;
		items.resize(washed.size());
		for (size_t i = 0; i < washed.size(); ++i) {
			Dictionary d;
			d["pos"] = washed[i].pos;
			d["block_id"] = static_cast<int64_t>(washed[i].block_id);
			items[i] = d;
		}
		emit_signal("washed_away", items);
	}
}

uint8_t VoxelFluidSimulator::get_level_for_id(const FluidState &fluid, uint32_t model_id) const {
	auto it = fluid.id_to_level.find(model_id);
	if (it != fluid.id_to_level.end()) {
		return it->second;
	}
	return 0;
}

uint32_t VoxelFluidSimulator::get_id_for_level(const FluidState &fluid, uint8_t level) const {
	if (level == 0) {
		return 0;
	}
	if (level >= 8) {
		return fluid.config.source_id;
	}
	return fluid.config.level_ids[level - 1];
}

bool VoxelFluidSimulator::is_washable_block(const FluidState &fluid, uint32_t model_id) const {
	if (model_id == 0) {
		return false;
	}
	if (_washable_block_ids.find(model_id) != _washable_block_ids.end()) {
		return true;
	}
	const uint32_t mask = _washable_tags_mask | fluid.config.flow_into_tags_mask;
	if (mask != 0 && _baked_lib_cached != nullptr && _baked_lib_cached->has_model(model_id)) {
		if ((_baked_lib_cached->models[model_id].tags_mask & mask) != 0) {
			return true;
		}
	}
	return false;
}

bool VoxelFluidSimulator::is_solid_for_fluid(const FluidState &fluid, uint32_t model_id) const {
	if (model_id == 0) {
		return false;
	}
	if (get_level_for_id(fluid, model_id) > 0) {
		return false;
	}
	if (is_washable_block(fluid, model_id)) {
		return false;
	}
	if (_baked_lib_cached != nullptr && _baked_lib_cached->has_model(model_id)) {
		const blocky::BakedModel &m = _baked_lib_cached->models[model_id];
		if (m.empty) {
			return false;
		}
	}
	return true;
}

bool VoxelFluidSimulator::can_flow_into(
		const FluidState &fluid,
		Vector3i pos,
		uint8_t incoming_level,
		uint32_t &out_existing_id
) {
	if (!read_voxel_model_id(pos, out_existing_id)) {
		return false;
	}
	if (out_existing_id == 0) {
		return true;
	}
	const uint8_t existing_level = get_level_for_id(fluid, out_existing_id);
	if (existing_level > 0) {
		return incoming_level > existing_level;
	}
	return is_washable_block(fluid, out_existing_id);
}

int VoxelFluidSimulator::compute_drop_distance(FluidState &fluid, Vector3i start_pos, int max_dist) {
	if (max_dist <= 0) {
		return max_dist + 1;
	}
	// Short BFS checking for the nearest cell with empty/washable space below
	struct Node {
		Vector3i pos;
		int dist;
	};
	static thread_local StdVector<Node> queue;
	static thread_local StdUnorderedSet<Vector3i> visited;
	queue.clear();
	visited.clear();

	queue.push_back(Node{ start_pos, 0 });
	visited.insert(start_pos);
	size_t head = 0;

	while (head < queue.size()) {
		const Node cur = queue[head++];
		uint32_t below_id = 0;
		if (read_voxel_model_id(cur.pos + Vector3i(0, -1, 0), below_id)) {
			if (below_id == 0 || is_washable_block(fluid, below_id) || get_level_for_id(fluid, below_id) > 0) {
				// Found a drop!
				if (below_id == 0 || is_washable_block(fluid, below_id)) {
					return cur.dist;
				}
			}
		}
		if (cur.dist >= max_dist) {
			continue;
		}
		for (int i = 0; i < 4; ++i) {
			const Vector3i np = cur.pos + kHorizDirs[i];
			if (visited.find(np) != visited.end()) {
				continue;
			}
			uint32_t nid = 0;
			if (!read_voxel_model_id(np, nid)) {
				continue;
			}
			if (is_solid_for_fluid(fluid, nid)) {
				continue;
			}
			visited.insert(np);
			queue.push_back(Node{ np, cur.dist + 1 });
		}
	}
	return max_dist + 1;
}

void VoxelFluidSimulator::get_optimal_spread_dirs(FluidState &fluid, Vector3i pos, bool out_allow[4]) {
	const int max_d = fluid.config.bfs_drop_distance;
	if (max_d <= 0) {
		for (int i = 0; i < 4; ++i) {
			out_allow[i] = true;
		}
		return;
	}

	int dists[4];
	int best_dist = max_d + 1;
	for (int i = 0; i < 4; ++i) {
		const Vector3i np = pos + kHorizDirs[i];
		uint32_t nid = 0;
		if (!read_voxel_model_id(np, nid) || is_solid_for_fluid(fluid, nid)) {
			dists[i] = max_d + 2;
			continue;
		}
		// Direct drop right at this neighbor?
		uint32_t below_id = 0;
		if (read_voxel_model_id(np + Vector3i(0, -1, 0), below_id) &&
			(below_id == 0 || is_washable_block(fluid, below_id))) {
			dists[i] = 0;
		} else {
			dists[i] = compute_drop_distance(fluid, np, max_d - 1) + 1;
		}
		if (dists[i] < best_dist) {
			best_dist = dists[i];
		}
	}

	if (best_dist > max_d) {
		// No drop found nearby — spread equally on all valid horizontal directions
		for (int i = 0; i < 4; ++i) {
			out_allow[i] = true;
		}
	} else {
		for (int i = 0; i < 4; ++i) {
			out_allow[i] = (dists[i] == best_dist);
		}
	}
}

bool VoxelFluidSimulator::process_single_cell(
		FluidState &fluid,
		Vector3i pos,
		StdVector<WashedEntry> &out_washed
) {
	uint32_t cur_id = 0;
	if (!read_voxel_model_id(pos, cur_id)) {
		// Unloaded chunk — skip safely
		return false;
	}

	const uint8_t cur_level = get_level_for_id(fluid, cur_id);
	if (cur_level == 0) {
		// Check infinite source creation inside empty/washable cell if surrounded by >=2 sources over solid
		if (fluid.config.infinite_sources && (cur_id == 0 || is_washable_block(fluid, cur_id))) {
			int adj_sources = 0;
			for (int i = 0; i < 4; ++i) {
				uint32_t nid = 0;
				if (read_voxel_model_id(pos + kHorizDirs[i], nid) && get_level_for_id(fluid, nid) == 8) {
					adj_sources++;
				}
			}
			if (adj_sources >= 2) {
				uint32_t below_id = 0;
				if (read_voxel_model_id(pos + Vector3i(0, -1, 0), below_id) && is_solid_for_fluid(fluid, below_id)) {
					if (cur_id != 0) {
						out_washed.push_back(WashedEntry{ pos, cur_id });
					}
					if (write_voxel_model_id(pos, fluid.config.source_id)) {
						enqueue_neighbors(fluid, pos);
						return true;
					}
				}
			}
		}
		return false;
	}

	bool changed = false;

	// 1. Update level / drying for non-source flowing cells
	uint8_t effective_level = cur_level;
	if (cur_level < 8) {
		uint8_t new_level = 0;
		uint32_t above_id = 0;
		if (read_voxel_model_id(pos + Vector3i(0, 1, 0), above_id) && get_level_for_id(fluid, above_id) > 0) {
			new_level = fluid.config.drop_level;
		} else {
			uint8_t max_neighbor = 0;
			int adj_sources = 0;
			for (int i = 0; i < 4; ++i) {
				uint32_t nid = 0;
				if (read_voxel_model_id(pos + kHorizDirs[i], nid)) {
					const uint8_t nlev = get_level_for_id(fluid, nid);
					if (nlev > max_neighbor) {
						max_neighbor = nlev;
					}
					if (nlev == 8) {
						adj_sources++;
					}
				}
			}
			if (fluid.config.infinite_sources && adj_sources >= 2) {
				uint32_t below_id = 0;
				if (read_voxel_model_id(pos + Vector3i(0, -1, 0), below_id) && is_solid_for_fluid(fluid, below_id)) {
					new_level = 8;
				}
			}
			if (new_level == 0) {
				const int min_allowed = 8 - fluid.config.max_spread;
				if (max_neighbor > min_allowed && max_neighbor > 1) {
					new_level = max_neighbor - 1;
				} else {
					new_level = 0;
				}
			}
		}

		if (new_level != cur_level) {
			const uint32_t target_id = get_id_for_level(fluid, new_level);
			if (write_voxel_model_id(pos, target_id)) {
				changed = true;
				enqueue_neighbors(fluid, pos);
				effective_level = new_level;
			}
			if (new_level == 0) {
				return changed;
			}
		}
	}

	// 2. Flow downward first
	const Vector3i below_pos = pos + Vector3i(0, -1, 0);
	uint32_t below_id = 0;
	const bool below_loaded = read_voxel_model_id(below_pos, below_id);
	const bool can_drop_down = below_loaded && (below_id == 0 || is_washable_block(fluid, below_id) ||
			(get_level_for_id(fluid, below_id) > 0 && get_level_for_id(fluid, below_id) < fluid.config.drop_level));

	if (can_drop_down) {
		const uint32_t target_id = get_id_for_level(fluid, fluid.config.drop_level);
		if (below_id != target_id) {
			if (below_id != 0 && get_level_for_id(fluid, below_id) == 0) {
				out_washed.push_back(WashedEntry{ below_pos, below_id });
			}
			if (write_voxel_model_id(below_pos, target_id)) {
				changed = true;
				enqueue_neighbors(fluid, below_pos);
			}
		}
		// Flowing cells that can drop straight down do not spread sideways (Minecraft rule)
		if (effective_level < 8) {
			return changed;
		}
	}

	// 3. Horizontal spreading (sources always spread; flowing spreads when supported below)
	const int min_allowed = 8 - fluid.config.max_spread;
	if (effective_level <= 1 || effective_level <= min_allowed) {
		return changed;
	}
	const uint8_t spread_level = (effective_level == 8) ? 7 : (effective_level - 1);

	bool allow_dir[4] = { true, true, true, true };
	get_optimal_spread_dirs(fluid, pos, allow_dir);

	for (int i = 0; i < 4; ++i) {
		if (!allow_dir[i]) {
			continue;
		}
		const Vector3i np = pos + kHorizDirs[i];
		uint32_t existing_id = 0;
		if (!can_flow_into(fluid, np, spread_level, existing_id)) {
			continue;
		}

		uint8_t final_level = spread_level;
		if (fluid.config.infinite_sources) {
			int adj_sources = 0;
			for (int j = 0; j < 4; ++j) {
				uint32_t sid = 0;
				if (read_voxel_model_id(np + kHorizDirs[j], sid) && get_level_for_id(fluid, sid) == 8) {
					adj_sources++;
				}
			}
			if (adj_sources >= 2) {
				uint32_t n_below = 0;
				if (read_voxel_model_id(np + Vector3i(0, -1, 0), n_below) && is_solid_for_fluid(fluid, n_below)) {
					final_level = 8;
				}
			}
		}

		if (existing_id != 0 && get_level_for_id(fluid, existing_id) == 0) {
			out_washed.push_back(WashedEntry{ np, existing_id });
		}
		const uint32_t target_id = get_id_for_level(fluid, final_level);
		if (write_voxel_model_id(np, target_id)) {
			changed = true;
			enqueue_neighbors(fluid, np);
		}
	}

	return changed;
}

int VoxelFluidSimulator::process_fluid_queue(
		FluidState &fluid,
		int budget,
		StdVector<WashedEntry> &out_washed
) {
	int updates_done = 0;
	int changed_count = 0;
	while (!fluid.active_queue.empty() && updates_done < budget) {
		const Vector3i pos = fluid.active_queue.front();
		fluid.active_queue.pop_front();
		fluid.active_set.erase(pos);
		updates_done++;

		if (process_single_cell(fluid, pos, out_washed)) {
			changed_count++;
		}
	}
	return changed_count;
}

int VoxelFluidSimulator::step(float delta) {
	ZN_PROFILE_SCOPE();
	if (!_enabled || !is_ready() || delta <= 0.0f) {
		return 0;
	}

	bool any_due = false;
	for (FluidState &fluid : _fluids) {
		if (!fluid.active_queue.empty()) {
			fluid.timer += delta;
			if (fluid.timer >= fluid.config.tick_interval) {
				any_due = true;
			}
		} else {
			fluid.timer = 0.0f;
		}
	}
	if (!any_due) {
		return 0;
	}

	begin_step_cache();
	_washed_batch.clear();
	int remaining_budget = _max_updates_per_tick;
	int total_changed = 0;

	for (FluidState &fluid : _fluids) {
		if (remaining_budget <= 0) {
			break;
		}
		if (fluid.active_queue.empty() || fluid.timer < fluid.config.tick_interval) {
			continue;
		}
		fluid.timer -= fluid.config.tick_interval;
		if (fluid.timer > fluid.config.tick_interval) {
			fluid.timer = fluid.config.tick_interval;
		}

		const int prev_queue_size = static_cast<int>(fluid.active_queue.size());
		const int fluid_budget = math::min(remaining_budget, prev_queue_size);
		total_changed += process_fluid_queue(fluid, fluid_budget, _washed_batch);
		remaining_budget -= fluid_budget;
	}

	flush_step_cache(_washed_batch);
	return total_changed;
}

int VoxelFluidSimulator::force_step(int max_updates) {
	ZN_PROFILE_SCOPE();
	if (!is_ready()) {
		return 0;
	}
	const int budget = (max_updates > 0) ? max_updates : _max_updates_per_tick;
	begin_step_cache();
	_washed_batch.clear();
	int remaining = budget;
	int total_changed = 0;
	for (FluidState &fluid : _fluids) {
		if (remaining <= 0) {
			break;
		}
		const int fluid_budget = math::min(remaining, static_cast<int>(fluid.active_queue.size()));
		if (fluid_budget <= 0) {
			continue;
		}
		total_changed += process_fluid_queue(fluid, fluid_budget, _washed_batch);
		remaining -= fluid_budget;
	}
	flush_step_cache(_washed_batch);
	return total_changed;
}

int VoxelFluidSimulator::get_fluid_level_at(Vector3i pos, int fluid_index) {
	if (!is_ready() || fluid_index < 0 || fluid_index >= static_cast<int>(_fluids.size())) {
		return 0;
	}
	begin_step_cache();
	uint32_t mid = 0;
	const bool ok = read_voxel_model_id(pos, mid);
	_chunk_cache.clear();
	if (!ok) {
		return 0;
	}
	return get_level_for_id(_fluids[fluid_index], mid);
}

bool VoxelFluidSimulator::is_fluid_at(Vector3i pos) {
	if (!is_ready()) {
		return false;
	}
	begin_step_cache();
	uint32_t mid = 0;
	const bool ok = read_voxel_model_id(pos, mid);
	_chunk_cache.clear();
	if (!ok) {
		return false;
	}
	for (const FluidState &fluid : _fluids) {
		if (get_level_for_id(fluid, mid) > 0) {
			return true;
		}
	}
	return false;
}

void VoxelFluidSimulator::_bind_methods() {
	ClassDB::bind_method(D_METHOD("setup", "terrain"), &VoxelFluidSimulator::setup);
	ClassDB::bind_method(D_METHOD("set_terrain", "terrain"), &VoxelFluidSimulator::setup);
	ClassDB::bind_method(D_METHOD("is_ready"), &VoxelFluidSimulator::is_ready);

	ClassDB::bind_method(D_METHOD("register_fluid", "config"), &VoxelFluidSimulator::register_fluid);
	ClassDB::bind_method(D_METHOD("register_default_water"), &VoxelFluidSimulator::register_default_water);
	ClassDB::bind_method(D_METHOD("clear_fluids"), &VoxelFluidSimulator::clear_fluids);
	ClassDB::bind_method(D_METHOD("get_fluid_count"), &VoxelFluidSimulator::get_fluid_count);

	ClassDB::bind_method(D_METHOD("set_washable_tags_mask", "mask"), &VoxelFluidSimulator::set_washable_tags_mask);
	ClassDB::bind_method(D_METHOD("get_washable_tags_mask"), &VoxelFluidSimulator::get_washable_tags_mask);
	ClassDB::bind_method(D_METHOD("add_washable_block_id", "block_id"), &VoxelFluidSimulator::add_washable_block_id);
	ClassDB::bind_method(D_METHOD("clear_washable_blocks"), &VoxelFluidSimulator::clear_washable_blocks);

	ClassDB::bind_method(D_METHOD("set_max_updates_per_tick", "count"), &VoxelFluidSimulator::set_max_updates_per_tick);
	ClassDB::bind_method(D_METHOD("get_max_updates_per_tick"), &VoxelFluidSimulator::get_max_updates_per_tick);
	ClassDB::bind_method(D_METHOD("set_enabled", "enabled"), &VoxelFluidSimulator::set_enabled);
	ClassDB::bind_method(D_METHOD("is_enabled"), &VoxelFluidSimulator::is_enabled);

	ClassDB::bind_method(D_METHOD("notify_block_changed", "pos"), &VoxelFluidSimulator::notify_block_changed);
	ClassDB::bind_method(D_METHOD("enqueue", "pos"), &VoxelFluidSimulator::enqueue);
	ClassDB::bind_method(D_METHOD("enqueue_area", "aabb"), &VoxelFluidSimulator::enqueue_area);
	ClassDB::bind_method(D_METHOD("clear"), &VoxelFluidSimulator::clear);
	ClassDB::bind_method(D_METHOD("get_active_count"), &VoxelFluidSimulator::get_active_count);
	ClassDB::bind_method(D_METHOD("dump_active_positions"), &VoxelFluidSimulator::dump_active_positions);

	ClassDB::bind_method(D_METHOD("step", "delta"), &VoxelFluidSimulator::step);
	ClassDB::bind_method(D_METHOD("force_step", "max_updates"), &VoxelFluidSimulator::force_step, DEFVAL(-1));

	ClassDB::bind_method(
			D_METHOD("get_fluid_level_at", "pos", "fluid_index"),
			&VoxelFluidSimulator::get_fluid_level_at,
			DEFVAL(0)
	);
	ClassDB::bind_method(D_METHOD("is_fluid_at", "pos"), &VoxelFluidSimulator::is_fluid_at);

	ADD_SIGNAL(MethodInfo("washed_away", PropertyInfo(Variant::ARRAY, "items")));
}

} // namespace zylann::voxel
