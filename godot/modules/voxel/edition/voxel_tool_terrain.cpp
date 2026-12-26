#include "voxel_tool_terrain.h"
#include "../meshers/blocky/voxel_mesher_blocky.h"
#include "../meshers/cubes/voxel_mesher_cubes.h"
#include "../storage/metadata/voxel_metadata_variant.h"
#include "../storage/voxel_buffer_gd.h"
#include "../storage/voxel_data.h"
#include "../storage/voxel_light_engine.h"
#include "../terrain/fixed_lod/voxel_terrain.h"
#include "../util/godot/classes/ref_counted.h"
#include "../util/godot/core/array.h"
#include "../util/godot/core/packed_arrays.h"
#include "../util/godot/core/string.h"
#include "../util/math/conv.h"
#include "raycast.h"

using namespace zylann::godot;

namespace zylann::voxel {

namespace {

class VoxelTerrainLightAccessor : public IVoxelLightAccessor {
public:
	VoxelTerrainLightAccessor(VoxelTerrain *terrain, const blocky::BakedLibrary *library) :
			_terrain(terrain), _library(library) {
		ZN_ASSERT(_terrain != nullptr);
	}

	uint16_t get_type(Vector3i pos) override {
		if (_terrain == nullptr) {
			return 0;
		}
		if (_library != nullptr) {
			const StdString name = _terrain->get_storage().get_voxel_name(pos);
			if (!name.empty()) {
				auto it = _library->model_index_by_name.find(name);
				if (it != _library->model_index_by_name.end()) {
					return static_cast<uint16_t>(it->second);
				}
			}
		}
		VoxelSingleValue defval;
		defval.i = 0;
		return _terrain->get_storage().get_voxel(pos, VoxelBuffer::CHANNEL_TYPE, defval).i;
	}

	uint8_t get_variant(Vector3i pos) const override {
		if (_terrain == nullptr) {
			return 0;
		}
		VoxelSingleValue defval;
		defval.i = 0;
		return static_cast<uint8_t>(_terrain->get_storage().get_voxel(pos, VoxelBuffer::CHANNEL_VARIANT, defval).i);
	}

	uint8_t get_light(Vector3i pos) override {
		if (_terrain == nullptr) {
			return 0;
		}
		VoxelSingleValue defval;
		defval.i = 0;
		return _terrain->get_storage().get_voxel(pos, VoxelBuffer::CHANNEL_LIGHT, defval).i;
	}

	void set_light(Vector3i pos, uint8_t light) override {
		if (_terrain == nullptr) {
			return;
		}
		if (_terrain->get_storage().try_set_voxel(light, pos, VoxelBuffer::CHANNEL_LIGHT)) {
			if (_has_dirty) {
				_dirty_min = math::min(_dirty_min, pos);
				_dirty_max = math::max(_dirty_max, pos);
			} else {
				_dirty_min = pos;
				_dirty_max = pos;
				_has_dirty = true;
			}
		}
	}

	uint16_t get_light_color(Vector3i pos) override {
		if (_terrain == nullptr) {
			return 0;
		}
		VoxelSingleValue defval;
		defval.i = 0;
		return static_cast<uint16_t>(
				_terrain->get_storage().get_voxel(pos, VoxelBuffer::CHANNEL_LIGHT_COLOR, defval).i
		);
	}

	void set_light_color(Vector3i pos, uint16_t rgb) override {
		if (_terrain == nullptr) {
			return;
		}
		if (_terrain->get_storage().try_set_light_color(rgb, pos)) {
			if (_has_dirty) {
				_dirty_min = math::min(_dirty_min, pos);
				_dirty_max = math::max(_dirty_max, pos);
			} else {
				_dirty_min = pos;
				_dirty_max = pos;
				_has_dirty = true;
			}
		}
	}

	bool ensure_light_color_storage() override {
		return _terrain != nullptr;
	}

	bool is_valid_pos(Vector3i pos) const override {
		if (_terrain == nullptr) {
			return false;
		}
		if (!_terrain->get_bounds().contains(pos)) {
			return false;
		}
		const Vector3i bpos = _terrain->get_storage().voxel_to_block(pos);
		if (bpos == _last_bpos) {
			return _last_bpos_valid;
		}
		_last_bpos = bpos;
		_last_bpos_valid = _terrain->get_storage().has_block(bpos, 0);
		return _last_bpos_valid;
	}

	const blocky::BakedLibrary *get_library() const override {
		return _library;
	}

	bool has_dirty() const {
		return _has_dirty;
	}

	Box3i get_dirty_box() const {
		if (!_has_dirty) {
			return Box3i();
		}
		return Box3i::from_min_max(_dirty_min, _dirty_max + Vector3i(1, 1, 1));
	}

private:
	VoxelTerrain *_terrain = nullptr;
	const blocky::BakedLibrary *_library = nullptr;
	Vector3i _dirty_min;
	Vector3i _dirty_max;
	bool _has_dirty = false;
	mutable Vector3i _last_bpos = Vector3i(0x3fffffff, 0x3fffffff, 0x3fffffff);
	mutable bool _last_bpos_valid = false;
};

} // namespace

VoxelToolTerrain::VoxelToolTerrain() {
	_random.randomize();
}

VoxelToolTerrain::VoxelToolTerrain(VoxelTerrain *terrain) {
	ERR_FAIL_COND(terrain == nullptr);
	_terrain = terrain;
	// Don't destroy the terrain while a voxel tool still references it
}

bool VoxelToolTerrain::is_area_editable(const Box3i &box) const {
	ERR_FAIL_COND_V(_terrain == nullptr, false);
	// TODO Take volume bounds into account
	return _terrain->get_storage().is_area_loaded(box);
}

Ref<VoxelRaycastResult> VoxelToolTerrain::raycast(
		Vector3 p_pos,
		Vector3 p_dir,
		float p_max_distance,
		uint32_t p_collision_mask
) {
	return raycast_generic_world(
			_terrain->get_storage(),
			_terrain->get_mesher(),
			_terrain->get_global_transform(),
			p_pos,
			p_dir,
			p_max_distance,
			p_collision_mask,
			0,
			_raycast_normal_enabled
	);
}

void VoxelToolTerrain::copy(
		const Vector3i pos,
		VoxelBuffer &dst,
		const uint8_t p_channels_mask,
		const bool with_metadata
) const {
	ERR_FAIL_COND(_terrain == nullptr);
	const uint8_t channels_mask = (p_channels_mask == 0) ? (1 << _channel) : p_channels_mask;
	_terrain->get_storage().copy(pos, dst, channels_mask, with_metadata);
}

void VoxelToolTerrain::paste(Vector3i pos, const VoxelBuffer &src, uint8_t channels_mask) {
	ERR_FAIL_COND(_terrain == nullptr);
	if (channels_mask == 0) {
		channels_mask = (1 << _channel);
	}
	_terrain->get_storage().paste(pos, src, channels_mask, false, true);
	_post_edit(Box3i(pos, src.get_size()));
}

void VoxelToolTerrain::paste_masked(
		Vector3i pos,
		Ref<godot::VoxelBuffer> p_voxels,
		uint8_t channels_mask,
		uint8_t mask_channel,
		uint64_t mask_value
) {
	ERR_FAIL_COND(_terrain == nullptr);
	ERR_FAIL_COND(p_voxels.is_null());
	if (channels_mask == 0) {
		channels_mask = (1 << _channel);
	}
	_terrain->get_storage().paste_masked(pos, p_voxels->get_buffer(), channels_mask, mask_channel, mask_value, false);
	_post_edit(Box3i(pos, p_voxels->get_buffer().get_size()));
}

void VoxelToolTerrain::paste_masked_writable_list(
		Vector3i pos,
		Ref<godot::VoxelBuffer> p_voxels,
		uint8_t channels_mask,
		uint8_t src_mask_channel,
		uint64_t src_mask_value,
		uint8_t dst_mask_channel,
		PackedInt32Array dst_writable_list
) {
	ERR_FAIL_COND(_terrain == nullptr);
	ERR_FAIL_COND(p_voxels.is_null());
	if (channels_mask == 0) {
		channels_mask = (1 << _channel);
	}
	_terrain->get_storage().paste_masked_writable_list(
			pos,
			p_voxels->get_buffer(),
			channels_mask,
			src_mask_channel,
			src_mask_value,
			dst_mask_channel,
			to_span(dst_writable_list),
			false
	);
	_post_edit(Box3i(pos, p_voxels->get_buffer().get_size()));
}

void VoxelToolTerrain::do_box(Vector3i begin, Vector3i end) {
	ZN_PROFILE_SCOPE();
	ERR_FAIL_COND(_terrain == nullptr);

	if (get_channel() != VoxelBuffer::CHANNEL_SDF) {
		// Fallback on generic do_box, which pretty much does a naive fill in the exact boundaries, though it's still
		// slower than necessary because it uses random access.
		// TODO Make it so generic ops can do that too without an extra margin and without superfluous calculations
		VoxelTool::do_box(begin, end);
		return;
	}

	ops::DoShapeChunked<ops::SdfAxisAlignedBox, ops::VoxelDataGridAccess> op;
	op.shape.center = to_vec3f(begin + end) * 0.5f;
	op.shape.half_size = to_vec3f(end - begin) * 0.5f;
	op.shape.sdf_scale = get_sdf_scale();
	op.box = op.shape.get_box().clipped(_terrain->get_bounds());
	op.mode = ops::Mode(get_mode());
	op.texture_params = _texture_params;
	op.blocky_value = _value;
	op.channel = get_channel();
	op.strength = get_sdf_strength();

	if (!is_area_editable(op.box)) {
		ZN_PRINT_WARNING("Area not editable");
		return;
	}

	VoxelData &data = _terrain->get_storage();

	VoxelDataGrid grid;
	data.get_blocks_grid(grid, op.box, 0);
	op.block_access.grid = &grid;

	{
		VoxelDataGrid::LockWrite wlock(grid);
		op();
	}

	_post_edit(op.box);
}

void VoxelToolTerrain::do_sphere(Vector3 center, float radius) {
	ZN_PROFILE_SCOPE();
	ERR_FAIL_COND(_terrain == nullptr);

	ops::DoSphere op;
	op.shape.center = to_vec3f(center);
	op.shape.radius = radius;
	op.shape.sdf_scale = get_sdf_scale();
	op.box = op.shape.get_box().clipped(_terrain->get_bounds());
	op.mode = ops::Mode(get_mode());
	op.texture_params = _texture_params;
	op.blocky_value = _value;
	op.channel = get_channel();
	op.strength = get_sdf_strength();

	if (!is_area_editable(op.box)) {
		ZN_PRINT_WARNING("Area not editable");
		return;
	}

	VoxelData &data = _terrain->get_storage();

	data.get_blocks_grid(op.blocks, op.box, 0);
	op();

	_post_edit(op.box);
}

void VoxelToolTerrain::do_hemisphere(Vector3 center, float radius, Vector3 flat_direction, float smoothness) {
	ZN_PROFILE_SCOPE();
	ERR_FAIL_COND(_terrain == nullptr);

	ops::DoShapeChunked<ops::SdfHemisphere, ops::VoxelDataGridAccess> op;
	op.shape.center = to_vec3f(center);
	op.shape.radius = radius;
	op.shape.flat_direction = to_vec3f(flat_direction);
	op.shape.plane_d = flat_direction.dot(center);
	op.shape.smoothness = smoothness;
	op.shape.sdf_scale = get_sdf_scale();
	op.box = op.shape.get_box().clipped(_terrain->get_bounds());
	op.mode = ops::Mode(get_mode());
	op.texture_params = _texture_params;
	op.blocky_value = _value;
	op.channel = get_channel();
	op.strength = get_sdf_strength();

	if (!is_area_editable(op.box)) {
		ZN_PRINT_WARNING("Area not editable");
		return;
	}

	VoxelData &data = _terrain->get_storage();

	VoxelDataGrid grid;
	data.get_blocks_grid(grid, op.box, 0);
	op.block_access.grid = &grid;

	{
		VoxelDataGrid::LockWrite wlock(grid);
		op();
	}

	_post_edit(op.box);
}

uint64_t VoxelToolTerrain::_get_voxel(Vector3i pos) const {
	ERR_FAIL_COND_V(_terrain == nullptr, 0);
	if (_channel == VoxelBuffer::CHANNEL_TYPE) {
		bool has_pal = false;
		StdString name;
		uint32_t legacy_id = 0;
		if (_terrain->get_storage().get_voxel_palette_entry(pos, has_pal, name, legacy_id) && has_pal) {
			if (name.empty()) {
				return legacy_id;
			}
			Ref<VoxelMesherBlocky> blocky_mesher = _terrain->get_mesher();
			if (blocky_mesher.is_valid()) {
				Ref<VoxelBlockyLibraryBase> library = blocky_mesher->get_library();
				if (library.is_valid()) {
					RWLockRead lock(library->get_baked_data_rw_lock());
					const blocky::BakedLibrary &baked_lib = library->get_baked_data();
					auto it = baked_lib.model_index_by_name.find(name);
					if (it != baked_lib.model_index_by_name.end()) {
						return it->second;
					}
				}
			}
			return 0;
		}
	}
	VoxelSingleValue defval;
	defval.i = 0;
	return _terrain->get_storage().get_voxel(pos, _channel, defval).i;
}

float VoxelToolTerrain::_get_voxel_f(Vector3i pos) const {
	ERR_FAIL_COND_V(_terrain == nullptr, 0);
	return _terrain->get_storage().get_voxel_f(pos, _channel);
}

void VoxelToolTerrain::_set_voxel(Vector3i pos, uint64_t v) {
	ERR_FAIL_COND(_terrain == nullptr);
	_terrain->get_storage().try_set_voxel(v, pos, _channel);
}

void VoxelToolTerrain::_set_voxel_f(Vector3i pos, float v) {
	ERR_FAIL_COND(_terrain == nullptr);
	_terrain->get_storage().try_set_voxel_f(v, pos, _channel);
}

void VoxelToolTerrain::_post_edit(const Box3i &box) {
	ERR_FAIL_COND(_terrain == nullptr);
	_terrain->post_edit_area(box, true);
}

void VoxelToolTerrain::set_voxel(Vector3i pos, uint64_t v) {
	ERR_FAIL_COND(_terrain == nullptr);
	const Box3i box(pos, Vector3i(1, 1, 1));
	if (!is_area_editable(box)) {
		ZN_PRINT_WARNING("Area not editable");
		return;
	}

	if (_channel == VoxelBuffer::CHANNEL_VARIANT && _auto_light_enabled) {
		const uint8_t old_variant = static_cast<uint8_t>(_get_voxel(pos));
		const uint8_t new_variant = static_cast<uint8_t>(v);
		if (old_variant == new_variant) {
			return;
		}
		_set_voxel(pos, v);

		Ref<VoxelMesherBlocky> blocky_mesher = _terrain->get_mesher();
		if (blocky_mesher.is_valid() && blocky_mesher->get_light_enabled()) {
			Ref<VoxelBlockyLibraryBase> library = blocky_mesher->get_library();
			if (library.is_valid()) {
				RWLockRead lock(library->get_baked_data_rw_lock());
				const blocky::BakedLibrary &baked_lib = library->get_baked_data();
				VoxelTerrainLightAccessor accessor(_terrain, &baked_lib);
				VoxelLightEngine engine;
				const uint16_t type = accessor.get_type(pos);
				engine.on_variant_changed(accessor, pos, type, old_variant, new_variant);
				if (accessor.has_dirty()) {
					_post_edit(Box3i::get_bounding_box(box, accessor.get_dirty_box()));
					return;
				}
			}
		}
		_post_edit(box);
		return;
	}

	if (_channel != VoxelBuffer::CHANNEL_TYPE || !_auto_light_enabled) {
		_set_voxel(pos, v);
		_post_edit(box);
		return;
	}

	Ref<VoxelMesherBlocky> blocky_mesher = _terrain->get_mesher();
	if (!blocky_mesher.is_valid() || !blocky_mesher->get_light_enabled()) {
		_set_voxel(pos, v);
		_post_edit(box);
		return;
	}

	Ref<VoxelBlockyLibraryBase> library = blocky_mesher->get_library();
	if (!library.is_valid()) {
		_set_voxel(pos, v);
		_post_edit(box);
		return;
	}

	const uint16_t old_type = _get_voxel(pos);
	if (old_type == v) {
		return;
	}

	const uint8_t old_variant = static_cast<uint8_t>(
			_terrain->get_storage().get_voxel(pos, VoxelBuffer::CHANNEL_VARIANT, VoxelSingleValue{ 0 }).i);

	_set_voxel(pos, v);

	RWLockRead lock(library->get_baked_data_rw_lock());
	const blocky::BakedLibrary &baked_lib = library->get_baked_data();

	VoxelTerrainLightAccessor accessor(_terrain, &baked_lib);
	VoxelLightEngine engine;

	if (old_type != 0) {
		engine.on_block_removed(accessor, pos, old_type, old_variant);
	}
	if (v != 0) {
		engine.on_block_placed(accessor, pos, v, accessor.get_variant(pos));
	}

	Box3i edit_box = box;
	if (accessor.has_dirty()) {
		edit_box = Box3i::get_bounding_box(box, accessor.get_dirty_box());
	}
	_post_edit(edit_box);
}

void VoxelToolTerrain::set_voxel_by_name(Vector3i pos, const String &block_name) {
	ERR_FAIL_COND(_terrain == nullptr);
	const Box3i box(pos, Vector3i(1, 1, 1));
	if (!is_area_editable(box)) {
		ZN_PRINT_WARNING("Area not editable");
		return;
	}

	const StdString name_std = to_std_string(block_name);
	const StdString old_name = _terrain->get_storage().get_voxel_name(pos);
	const uint64_t old_raw = _terrain->get_storage().get_voxel(pos, VoxelBuffer::CHANNEL_TYPE, VoxelSingleValue{ 0 }).i;

	_terrain->get_storage().try_set_voxel_by_name(name_std, pos);

	if (_auto_light_enabled) {
		Ref<VoxelMesherBlocky> blocky_mesher = _terrain->get_mesher();
		if (blocky_mesher.is_valid() && blocky_mesher->get_light_enabled()) {
			Ref<VoxelBlockyLibraryBase> library = blocky_mesher->get_library();
			if (library.is_valid()) {
				RWLockRead lock(library->get_baked_data_rw_lock());
				const blocky::BakedLibrary &baked_lib = library->get_baked_data();

				uint32_t old_lib_id = static_cast<uint32_t>(old_raw);
				if (!old_name.empty()) {
					auto it_old = baked_lib.model_index_by_name.find(old_name);
					if (it_old != baked_lib.model_index_by_name.end()) {
						old_lib_id = it_old->second;
					}
				}
				uint32_t new_lib_id = 0;
				if (!name_std.empty()) {
					auto it_new = baked_lib.model_index_by_name.find(name_std);
					if (it_new != baked_lib.model_index_by_name.end()) {
						new_lib_id = it_new->second;
					}
				}

				if (old_lib_id != new_lib_id) {
					VoxelTerrainLightAccessor accessor(_terrain, &baked_lib);
					VoxelLightEngine engine;
					if (old_lib_id != 0) {
						engine.on_block_removed(accessor, pos, static_cast<uint16_t>(old_lib_id));
					}
					if (new_lib_id != 0) {
						engine.on_block_placed(accessor, pos, static_cast<uint16_t>(new_lib_id));
					}
					if (accessor.has_dirty()) {
						_post_edit(Box3i::get_bounding_box(box, accessor.get_dirty_box()));
						return;
					}
				}
			}
		}
	}

	_post_edit(box);
}

String VoxelToolTerrain::get_voxel_name(Vector3i pos) const {
	ERR_FAIL_COND_V(_terrain == nullptr, String());
	return to_godot(_terrain->get_storage().get_voxel_name(pos));
}

void VoxelToolTerrain::do_point(Vector3i pos) {
	if (_channel == VoxelBuffer::CHANNEL_SDF) {
		VoxelTool::do_point(pos);
	} else {
		set_voxel(pos, _mode == MODE_REMOVE ? _eraser_value : _value);
	}
}

void VoxelToolTerrain::update_light(Vector3i pos) {
	ERR_FAIL_COND(_terrain == nullptr);
	const Box3i box(pos, Vector3i(1, 1, 1));
	if (!is_area_editable(box)) {
		return;
	}

	Ref<VoxelMesherBlocky> blocky_mesher = _terrain->get_mesher();
	if (!blocky_mesher.is_valid() || !blocky_mesher->get_light_enabled()) {
		return;
	}

	Ref<VoxelBlockyLibraryBase> library = blocky_mesher->get_library();
	if (!library.is_valid()) {
		return;
	}

	RWLockRead lock(library->get_baked_data_rw_lock());
	const blocky::BakedLibrary &baked_lib = library->get_baked_data();

	VoxelTerrainLightAccessor accessor(_terrain, &baked_lib);
	VoxelLightEngine engine;

	const uint16_t type = accessor.get_type(pos);
	const uint8_t variant = accessor.get_variant(pos);
	if (type != 0) {
		engine.on_block_placed(accessor, pos, type, variant);
	} else {
		engine.on_block_removed(accessor, pos, 0);
	}

	if (accessor.has_dirty()) {
		_post_edit(accessor.get_dirty_box());
	}
}

void VoxelToolTerrain::set_voxel_metadata(const Vector3i pos, const Variant &meta) {
	ERR_FAIL_COND(_terrain == nullptr);
	VoxelData &data = _terrain->get_storage();
	data.set_voxel_metadata(pos, meta);
	_terrain->post_edit_area(Box3i(pos, Vector3i(1, 1, 1)), false);
}

Variant VoxelToolTerrain::get_voxel_metadata(const Vector3i pos) const {
	ERR_FAIL_COND_V(_terrain == nullptr, Variant());
	VoxelData &data = _terrain->get_storage();
	return data.get_voxel_metadata(pos);
}

namespace {
Ref<VoxelBlockyLibraryBase> get_voxel_library(const VoxelTerrain &terrain) {
	Ref<VoxelMesherBlocky> blocky_mesher = terrain.get_mesher();
	if (blocky_mesher.is_valid()) {
		return blocky_mesher->get_library();
	}
	return Ref<VoxelBlockyLibraryBase>();
}
} // namespace

// TODO This function snaps the given AABB to blocks, this is not intuitive. Should figure out a way to respect the
// area. Executes a function on random voxels in the provided area, using the type channel. This allows to implement
// slow "natural" cellular automata behavior, as can be seen in Minecraft.
void VoxelToolTerrain::run_blocky_random_tick(
		const AABB voxel_area,
		const int voxel_count,
		const Callable &callback,
		const int batch_count,
		const uint32_t tags_mask
) {
	ZN_PROFILE_SCOPE();

	ERR_FAIL_COND(_terrain == nullptr);
	ERR_FAIL_COND_MSG(
			get_voxel_library(*_terrain).is_null(),
			String("This function requires a volume using {0} with a valid library")
					.format(varray(VoxelMesherBlocky::get_class_static()))
	);
	ERR_FAIL_COND(callback.is_null());
	ERR_FAIL_COND(batch_count <= 0);
	ERR_FAIL_COND(voxel_count < 0);
	ERR_FAIL_COND(!math::is_valid_size(voxel_area.size));

	if (voxel_count == 0) {
		return;
	}

	const VoxelBlockyLibraryBase &lib = **get_voxel_library(*_terrain);
	VoxelData &data = _terrain->get_storage();

	zylann::voxel::run_blocky_random_tick(
			data, voxel_area, lib, _random, voxel_count, batch_count, tags_mask, callback
	);
}

void VoxelToolTerrain::for_each_voxel_metadata_in_area(AABB voxel_area, const Callable &callback) {
	ERR_FAIL_COND(_terrain == nullptr);
	ERR_FAIL_COND(callback.is_null());
	ERR_FAIL_COND(!math::is_valid_size(voxel_area.size));

	const Box3i voxel_box = Box3i(math::floor_to_int(voxel_area.position), math::floor_to_int(voxel_area.size));
	ERR_FAIL_COND(!is_area_editable(voxel_box));

	const Box3i data_block_box = voxel_box.downscaled(_terrain->get_data_block_size());

	VoxelData &data = _terrain->get_storage();

	data_block_box.for_each_cell([&data, &callback, voxel_box](Vector3i block_pos) {
		std::shared_ptr<VoxelBuffer> voxels_ptr = data.try_get_block_voxels(block_pos);

		if (voxels_ptr == nullptr) {
			return;
		}

		const Vector3i block_origin = block_pos * data.get_block_size();
		const Box3i rel_voxel_box(voxel_box.position - block_origin, voxel_box.size);
		// TODO Worth it locking blocks for metadata?
		// For read or write? We'd have to specify as argument and trust the user... since metadata can contain
		// reference types.

		voxels_ptr->for_each_voxel_metadata_in_area(
				rel_voxel_box, [&callback, block_origin](Vector3i rel_pos, const VoxelMetadata &meta) {
					const Variant v = godot::get_as_variant(meta);
					const Vector3i key = rel_pos + block_origin;
#ifdef ZN_GODOT
					const Variant key_v = key;
					const Variant *args[2] = { &key_v, &v };
					Callable::CallError err;
					Variant retval; // We don't care about the return value, Callable API requires it
					callback.callp(args, 2, retval, err);

					ERR_FAIL_COND_MSG(
							err.error != Callable::CallError::CALL_OK,
							String("Callable failed at {0}").format(varray(key))
					);
#elif defined(ZN_GODOT_EXTENSION)
					// TODO GDX: No way to detect or report errors when calling a Callable. Do I need to?
					callback.call(key, v);
#endif
				}
		);
	});
}

void VoxelToolTerrain::do_path(Span<const Vector3> positions, Span<const float> radii) {
	ZN_ASSERT_RETURN(_terrain != nullptr);
	do_path_chunked(_terrain->get_storage(), positions, radii, false);
}

#ifdef VOXEL_ENABLE_MESH_SDF
void VoxelToolTerrain::do_mesh(const VoxelMeshSDF &mesh_sdf, const Transform3D &transform, const float isolevel) {
	ZN_ASSERT_RETURN(_terrain != nullptr);
	do_mesh_chunked(mesh_sdf, _terrain->get_storage(), transform, isolevel, false);
}
#endif

VoxelFormat VoxelToolTerrain::get_format() const {
	ZN_ASSERT(_terrain != nullptr);
	return _terrain->get_storage().get_format();
}

void VoxelToolTerrain::_bind_methods() {
	ClassDB::bind_method(
			D_METHOD("run_blocky_random_tick", "area", "voxel_count", "callback", "batch_count", "tags_mask"),
			&VoxelToolTerrain::run_blocky_random_tick,
			DEFVAL(16),
			DEFVAL(0xffffffff)
	);
	ClassDB::bind_method(
			D_METHOD("for_each_voxel_metadata_in_area", "voxel_area", "callback"),
			&VoxelToolTerrain::for_each_voxel_metadata_in_area
	);
	ClassDB::bind_method(
			D_METHOD("do_hemisphere", "center", "radius", "flat_direction", "smoothness"),
			&VoxelToolTerrain::do_hemisphere,
			DEFVAL(0.0)
	);
}

} // namespace zylann::voxel
