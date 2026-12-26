#ifndef VOXEL_FLUID_SIMULATOR_H
#define VOXEL_FLUID_SIMULATOR_H

#include "../meshers/blocky/blocky_baked_library.h"
#include "../meshers/blocky/voxel_blocky_library_base.h"
#include "../storage/voxel_data.h"
#include "../util/containers/std_unordered_map.h"
#include "../util/containers/std_unordered_set.h"
#include "../util/containers/std_vector.h"
#include "../util/godot/classes/ref_counted.h"
#include "../util/godot/core/array.h"
#include "../util/godot/core/dictionary.h"
#include "../util/godot/core/packed_arrays.h"
#include "../util/math/box3i.h"
#include "../util/math/vector3i.h"

#include <cstdint>
#include <deque>
#include <memory>

ZN_GODOT_FORWARD_DECLARE(class Node);

namespace zylann::voxel {

class VoxelTerrain;

// High-performance Minecraft-style cellular automata fluid simulator in C++.
// Operates directly on VoxelTerrain / VoxelData / VoxelBuffer with active queues,
// deduplication, per-tick budgeting, short BFS drop seeking, infinite sources,
// batched post_edit_area remeshing, and batched washed_away signals.
class VoxelFluidSimulator : public RefCounted {
	GDCLASS(VoxelFluidSimulator, RefCounted)

public:
	static constexpr int MAX_FLUID_LEVEL = 8; // 8 = source, 1..7 = flowing levels

	struct FluidConfig {
		String name;
		uint32_t source_id = 12;
		uint32_t level_ids[7] = { 217, 218, 219, 220, 221, 222, 223 }; // index 0 = level 1, index 6 = level 7
		uint8_t drop_level = 7; // level when flowing straight down
		int max_spread = 7; // 1..7
		int bfs_drop_distance = 5; // 0..6 short BFS lookahead for nearest drop
		float tick_interval = 0.25f; // seconds between fluid ticks
		bool infinite_sources = true;
		uint32_t flow_into_tags_mask = 0; // per-fluid washable tags_mask (combined with global)
	};

	VoxelFluidSimulator() = default;
	~VoxelFluidSimulator() override = default;

	// Setup
	void setup(Node *terrain_node);
	bool is_ready() const;

	// Fluid registration
	int register_fluid(const Dictionary &config);
	int register_default_water();
	void clear_fluids();
	int get_fluid_count() const { return static_cast<int>(_fluids.size()); }

	// Washable blocks configuration
	void set_washable_tags_mask(uint32_t mask) { _washable_tags_mask = mask; }
	uint32_t get_washable_tags_mask() const { return _washable_tags_mask; }
	void add_washable_block_id(int block_id);
	void clear_washable_blocks();

	// Simulation parameters
	void set_max_updates_per_tick(int count);
	int get_max_updates_per_tick() const { return _max_updates_per_tick; }

	void set_enabled(bool enabled) { _enabled = enabled; }
	bool is_enabled() const { return _enabled; }

	// Queue management
	void notify_block_changed(Vector3i pos);
	void enqueue(Vector3i pos);
	void enqueue_area(AABB aabb);
	void clear();
	int get_active_count() const;
	PackedVector3Array dump_active_positions() const;

	// Stepping
	int step(float delta);
	int force_step(int max_updates = -1);

	// Queries
	int get_fluid_level_at(Vector3i pos, int fluid_index = 0);
	bool is_fluid_at(Vector3i pos);

private:
	struct FluidState {
		FluidConfig config;
		StdUnorderedMap<uint32_t, uint8_t> id_to_level;
		std::deque<Vector3i> active_queue;
		StdUnorderedSet<Vector3i> active_set;
		float timer = 0.0f;
	};

	struct CachedChunk {
		std::shared_ptr<VoxelBuffer> voxels;
		StdVector<uint32_t> palette_lut;
		bool uses_palette = false;
		bool loaded = false;
		bool dirty = false;
		Box3i dirty_local_box;
		Vector3i size;
	};

	struct WashedEntry {
		Vector3i pos;
		uint32_t block_id;
	};

	void begin_step_cache();
	void flush_step_cache(StdVector<WashedEntry> &washed);
	CachedChunk *get_chunk(Vector3i bpos);

	bool read_voxel_model_id(Vector3i pos, uint32_t &out_model_id);
	bool write_voxel_model_id(Vector3i pos, uint32_t model_id);

	uint8_t get_level_for_id(const FluidState &fluid, uint32_t model_id) const;
	uint32_t get_id_for_level(const FluidState &fluid, uint8_t level) const;
	bool is_washable_block(const FluidState &fluid, uint32_t model_id) const;
	bool is_solid_for_fluid(const FluidState &fluid, uint32_t model_id) const;

	bool can_flow_into(const FluidState &fluid, Vector3i pos, uint8_t incoming_level, uint32_t &out_existing_id);
	int compute_drop_distance(FluidState &fluid, Vector3i start_pos, int max_dist);
	void get_optimal_spread_dirs(FluidState &fluid, Vector3i pos, bool out_allow[4]);

	void enqueue_for_fluid(FluidState &fluid, Vector3i pos);
	void enqueue_neighbors(FluidState &fluid, Vector3i pos);
	int process_fluid_queue(FluidState &fluid, int budget, StdVector<WashedEntry> &out_washed);
	bool process_single_cell(FluidState &fluid, Vector3i pos, StdVector<WashedEntry> &out_washed);

	static void _bind_methods();

	VoxelTerrain *_terrain = nullptr; // Non-owning reference (validated via ObjectID!)
	ObjectID _terrain_id;
	std::shared_ptr<VoxelData> _data;
	Ref<VoxelBlockyLibraryBase> _library;
	const blocky::BakedLibrary *_baked_lib_cached = nullptr;
	int _block_size_po2 = 4;
	int _block_size_mask = 15;

	StdVector<FluidState> _fluids;
	uint32_t _washable_tags_mask = 0;
	StdUnorderedSet<uint32_t> _washable_block_ids;

	int _max_updates_per_tick = 128;
	bool _enabled = true;

	// Per-step chunk cache (cleared & flushed at the end of each step)
	StdUnorderedMap<Vector3i, CachedChunk> _chunk_cache;
	StdVector<WashedEntry> _washed_batch;
};

} // namespace zylann::voxel

#endif // VOXEL_FLUID_SIMULATOR_H
