#ifndef VOXEL_PATHFINDER_H
#define VOXEL_PATHFINDER_H

#include "../meshers/blocky/blocky_baked_library.h"
#include "../meshers/blocky/voxel_blocky_library_base.h"
#include "../storage/voxel_data.h"
#include "../util/containers/std_unordered_map.h"
#include "../util/containers/std_vector.h"
#include "../util/godot/classes/ref_counted.h"
#include "../util/godot/core/dictionary.h"
#include "../util/godot/core/packed_arrays.h"
#include "../util/godot/core/typed_array.h"
#include "../util/math/vector3i.h"

#include <cstdint>
#include <memory>

ZN_GODOT_FORWARD_DECLARE(class Node);

namespace zylann::voxel {

class VoxelTerrain;

// High-performance 3D voxel A* pathfinder with direct VoxelData/VoxelBuffer access,
// variable agent footprint/height, block classification via overrides or tags_mask,
// partial paths, 3D DDA visibility checks, and path smoothing.
class VoxelPathfinder : public RefCounted {
	GDCLASS(VoxelPathfinder, RefCounted)

public:
	enum BlockCategory : uint8_t {
		BLOCK_PASSABLE = 0,
		BLOCK_SOLID = 1,
		BLOCK_STEP_HALF = 2,
		BLOCK_OBSTACLE = 3,
		BLOCK_LIQUID = 4,
		BLOCK_HAZARD = 5,
		BLOCK_DOOR_OPEN = 6,
		BLOCK_DOOR_CLOSED = 7,
		BLOCK_UNLOADED = 255
	};

	struct AgentProfile {
		int width = 1;
		int height = 2;
		int max_step_up = 1;
		int max_drop_down = 3;
		bool can_swim = false;
		bool avoid_water = true;
		bool avoid_hazards = true;
		bool can_open_doors = true;
		bool allow_diagonal = true;
		bool allow_partial_path = true;
		bool smooth_path = false;
		float cost_straight = 1.0f;
		float cost_diagonal = 1.4142135f;
		float cost_step_up = 1.5f;
		float cost_drop_base = 1.2f;
		float cost_drop_per_block = 0.5f;
		float cost_liquid = 4.0f;
		float cost_hazard = 12.0f;
		float cost_door_closed = 1.5f;
		float heuristic_weight = 1.15f;
		int max_iterations = 4096;
		int max_radius = 48;
	};

	VoxelPathfinder();
	~VoxelPathfinder() override = default;

	// Setup / terrain binding
	void set_terrain(Node *terrain_node);
	void set_voxel_data(std::shared_ptr<VoxelData> data, Ref<VoxelBlockyLibraryBase> library);
	bool is_ready() const;

	// Block classification configuration
	void set_block_category(int block_id, int category);
	void set_block_category_by_name(const String &block_name, int category);
	void clear_block_categories();
	void set_category_tags_mask(int category, uint32_t tags_mask);
	uint32_t get_category_tags_mask(int category) const;
	void clear_category_tags_masks();

	// Agent profile configuration
	void set_agent_profile(const Dictionary &profile);
	Dictionary get_agent_profile() const;

	void set_width(int width);
	int get_width() const { return _profile.width; }

	void set_height(int height);
	int get_height() const { return _profile.height; }

	void set_max_step_up(int step);
	int get_max_step_up() const { return _profile.max_step_up; }

	void set_max_drop_down(int drop);
	int get_max_drop_down() const { return _profile.max_drop_down; }

	void set_can_swim(bool enabled) { _profile.can_swim = enabled; }
	bool get_can_swim() const { return _profile.can_swim; }

	void set_avoid_water(bool enabled) { _profile.avoid_water = enabled; }
	bool get_avoid_water() const { return _profile.avoid_water; }

	void set_avoid_hazards(bool enabled) { _profile.avoid_hazards = enabled; }
	bool get_avoid_hazards() const { return _profile.avoid_hazards; }

	void set_can_open_doors(bool enabled) { _profile.can_open_doors = enabled; }
	bool get_can_open_doors() const { return _profile.can_open_doors; }

	void set_allow_diagonal(bool enabled) { _profile.allow_diagonal = enabled; }
	bool get_allow_diagonal() const { return _profile.allow_diagonal; }

	void set_allow_partial_path(bool enabled) { _profile.allow_partial_path = enabled; }
	bool get_allow_partial_path() const { return _profile.allow_partial_path; }

	void set_smooth_path_enabled(bool enabled) { _profile.smooth_path = enabled; }
	bool is_smooth_path_enabled() const { return _profile.smooth_path; }

	void set_max_iterations(int max_iter);
	int get_max_iterations() const { return _profile.max_iterations; }

	void set_heuristic_weight(float weight);
	float get_heuristic_weight() const { return _profile.heuristic_weight; }

	void set_max_radius(int radius);
	int get_max_radius() const { return _profile.max_radius; }

	// Pathfinding & spatial queries
	TypedArray<Vector3i> find_path(Vector3i start, Vector3i target);
	PackedVector3Array find_path_world(Vector3 start_world, Vector3 target_world);
	Dictionary find_path_detailed(Vector3i start, Vector3i target);

	Vector3i find_ground(Vector3i pos, int max_down = 8, int max_up = 4);
	bool is_standable(Vector3i pos);
	int get_block_category_at(Vector3i pos);
	bool raycast_visibility(Vector3i from, Vector3i to);
	TypedArray<Vector3i> smooth_path(const TypedArray<Vector3i> &path);

	// Stats from last find_path query
	bool has_reached_target() const { return _last_reached; }
	bool is_path_partial() const { return _last_partial; }
	int get_last_iterations() const { return _last_iterations; }
	int get_last_visited_count() const { return _last_visited_count; }

private:
	struct CachedChunk {
		std::shared_ptr<VoxelBuffer> voxels;
		StdVector<uint32_t> palette_lut;
		Span<const uint8_t> types_8;
		Span<const uint16_t> types_16;
		Span<const uint32_t> types_32;
		uint32_t uniform_type = 0;
		bool types_uniform = true;
		bool uses_palette = false;
		Span<const uint8_t> vars_8;
		uint8_t uniform_var = 0;
		bool vars_uniform = true;
		Vector3i size;
		bool loaded = false;
	};

	struct SearchNode {
		Vector3i pos;
		float g = 0.0f;
		float f = 0.0f;
		uint32_t parent = UINT32_MAX;
		bool closed = false;
	};

	struct HeapEntry {
		float f;
		uint32_t node_idx;
	};

	struct MapSlot {
		Vector3i key;
		uint32_t node_idx = 0;
		uint32_t stamp = 0;
	};

	// Fast per-query chunk cache (cleared at start of each query so terrain edits are always visible)
	void begin_query();
	const CachedChunk &get_chunk_cached(Vector3i bpos);
	BlockCategory sample_category(Vector3i pos);
	BlockCategory classify_model(uint32_t model_id, uint8_t variant_id, const blocky::BakedLibrary *lib) const;

	bool is_cell_passable(Vector3i pos, float &out_extra_cost, bool &out_is_liquid, bool &out_is_hazard);
	bool is_footprint_clear(Vector3i anchor, int height, float &out_extra_cost);
	bool is_standable_internal(Vector3i anchor, float &out_extra_cost, bool &out_on_half_step);
	bool can_step_to(Vector3i cur, Vector3i next, float &out_move_cost);
	bool find_nearest_standable(Vector3i pos, int radius, Vector3i &out_pos, bool block_across_walls = true);
	bool has_unblocked_snap_line(Vector3i from, Vector3i to);
	bool check_line_clear(Vector3i from, Vector3i to);

	bool run_astar(Vector3i start, Vector3i target, StdVector<Vector3i> &out_path);
	void smooth_path_internal(const StdVector<Vector3i> &in_path, StdVector<Vector3i> &out_path);

	// Open-addressing hash map for visited nodes (zero allocations between queries)
	void reset_node_map(size_t min_capacity);
	uint32_t *find_or_insert_node(Vector3i pos, bool &out_inserted);
	void heap_push(HeapEntry entry);
	HeapEntry heap_pop();

	static void _bind_methods();

	std::shared_ptr<VoxelData> _data;
	Ref<VoxelBlockyLibraryBase> _library;
	const blocky::BakedLibrary *_baked_lib_cached = nullptr;
	int _block_size_po2 = 4;
	int _block_size_mask = 15;

	AgentProfile _profile;

	StdUnorderedMap<uint32_t, uint8_t> _category_by_id;
	StdUnorderedMap<StdString, uint8_t> _category_by_name;
	uint32_t _category_tags_masks[8] = { 0 };

	// Reusable per-query buffers (arena allocation)
	StdUnorderedMap<Vector3i, CachedChunk> _chunk_cache;
	StdVector<SearchNode> _nodes;
	StdVector<HeapEntry> _heap;
	StdVector<MapSlot> _node_map;
	uint32_t _map_stamp = 1;
	size_t _node_map_mask = 0;

	StdVector<Vector3i> _tmp_path;
	StdVector<Vector3i> _tmp_smoothed;

	// Last query stats
	bool _last_reached = false;
	bool _last_partial = false;
	int _last_iterations = 0;
	int _last_visited_count = 0;
};

} // namespace zylann::voxel

VARIANT_ENUM_CAST(zylann::voxel::VoxelPathfinder::BlockCategory)

#endif // VOXEL_PATHFINDER_H
