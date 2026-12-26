#include "voxel_tool_multipass_generator.h"
#include "../../edition/funcs.h"
#include "../../storage/voxel_buffer_gd.h"
#include "../../util/containers/dynamic_bitset.h"
#include "../../util/godot/core/packed_arrays.h"
#include "../../util/math/vector3.h"
#include "../../util/string/format.h"

#ifdef ZN_GODOT
#include "../../util/godot/core/class_db.h"
#endif

namespace zylann::voxel {

using namespace VoxelGeneratorMultipassCBStructs;

// Ref<VoxelToolMultipassGenerator> VoxelToolMultipassGenerator::create_offline(
// 		Vector3i grid_origin_blocks, Vector3i grid_size_blocks, Vector3i main_block_position, int block_size_po2) {
// 	Ref<VoxelToolMultipassGenerator> tool;
// 	tool.instantiate();
// 	tool->_offline_blocks.resize(Vector3iUtil::get_volume(grid_size_blocks));

// 	tool->_offline_block_pointers.reserve(tool->_offline_blocks.size());
// 	for (VoxelGeneratorMultipassCBStructs::Block &block : tool->_offline_blocks) {
// 		block.voxels.create(Vector3iUtil::create(1 << block_size_po2));
// 		tool->_offline_block_pointers.push_back(&block);
// 	}

// 	PassInput input;
// 	input.grid = to_span(tool->_offline_block_pointers);
// 	input.block_size = 1 << block_size_po2;
// 	input.main_block_position = main_block_position;
// 	input.grid_origin = grid_origin_blocks;
// 	input.grid_size = grid_size_blocks;
// 	tool->_pass_input = input;

// 	tool->_is_offline = true;

// 	return tool;
// }

void VoxelToolMultipassGenerator::set_pass_input(PassInput &pass_input) {
	// ZN_ASSERT(!_is_offline);

	_pass_input = pass_input;

	// TODO Perhaps we should always pass block size as a power of two index
	ZN_ASSERT(math::is_power_of_two(pass_input.block_size));
	_block_size_po2 = math::get_shift_from_power_of_two_32(pass_input.block_size);
	_block_size_mask = pass_input.block_size - 1;

	_editable_voxel_box =
			Box3i(_pass_input.grid_origin * _pass_input.block_size, _pass_input.grid_size * _pass_input.block_size);
}

bool VoxelToolMultipassGenerator::is_area_editable(const Box3i &box) const {
	return _editable_voxel_box.encloses(box);
}

namespace {
inline VoxelBuffer *get_pass_input_block(PassInput &pi, const Vector3i &bpos) {
	const Vector3i rbpos = bpos - pi.grid_origin;
	const Vector3i gs = pi.grid_size;
	if (rbpos.x < 0 || rbpos.y < 0 || rbpos.z < 0 || rbpos.x >= gs.x || rbpos.y >= gs.y || rbpos.z >= gs.z) {
		return nullptr;
	}
	const unsigned int loc = Vector3iUtil::get_zxy_index(rbpos, gs);
	return &pi.grid[loc]->voxels;
}

VoxelBuffer *get_pass_input_block_w(void *ctx, Vector3i bpos) {
	PassInput *pi = static_cast<PassInput *>(ctx);
	return get_pass_input_block(*pi, bpos);
}
// Just wrapping up for const...
const VoxelBuffer *get_pass_input_block_r(void *ctx, Vector3i bpos) {
	return get_pass_input_block_w(ctx, bpos);
}

struct GetPassInputBlock {
	PassInput &pi;
	VoxelBuffer *operator()(const Vector3i &bpos) const {
		return get_pass_input_block(pi, bpos);
	}
};

} // namespace

void VoxelToolMultipassGenerator::copy(
		const Vector3i pos,
		VoxelBuffer &dst,
		const uint8_t channels_mask,
		const bool with_metadata
) const {
	PassInput pass_input = _pass_input;
	copy_from_chunked_storage(
			dst, pos, _block_size_po2, channels_mask, &get_pass_input_block_r, &pass_input, with_metadata
	);
}

void VoxelToolMultipassGenerator::paste(Vector3i pos, const VoxelBuffer &src, uint8_t channels_mask) {
	paste_to_chunked_storage_tp(
			src, //
			pos,
			_block_size_po2,
			channels_mask,
			GetPassInputBlock{ _pass_input },
			paste_functors::Default()
	);
}

void VoxelToolMultipassGenerator::paste_masked(
		Vector3i pos,
		Ref<godot::VoxelBuffer> p_voxels,
		uint8_t channels_mask,
		uint8_t mask_channel,
		uint64_t mask_value
) {
	ZN_ASSERT_RETURN(p_voxels.is_valid());
	const VoxelBuffer &src = p_voxels->get_buffer();

	paste_to_chunked_storage_tp(
			src,
			pos,
			_block_size_po2,
			channels_mask,
			GetPassInputBlock{ _pass_input },
			paste_functors::SrcMasked{ mask_channel, mask_value }
	);
}

void VoxelToolMultipassGenerator::paste_masked_writable_list(
		Vector3i pos,
		Ref<godot::VoxelBuffer> p_voxels,
		uint8_t channels_mask,
		uint8_t src_mask_channel,
		uint64_t src_mask_value,
		uint8_t dst_mask_channel,
		PackedInt32Array dst_mask_values
) {
	ZN_ASSERT_RETURN(p_voxels.is_valid());
	ZN_ASSERT_RETURN(dst_mask_values.size() > 0);

	const VoxelBuffer &src = p_voxels->get_buffer();

	paste_to_chunked_storage_masked_writable_list(
			src,
			pos,
			_block_size_po2,
			channels_mask,
			GetPassInputBlock{ _pass_input },
			src_mask_channel,
			src_mask_value,
			dst_mask_channel,
			to_span(dst_mask_values)
	);
}

Block *VoxelToolMultipassGenerator::get_block_and_relative_position(
		Vector3i terrain_voxel_pos,
		Vector3i &out_voxel_rpos
) const {
	if (!_editable_voxel_box.contains(terrain_voxel_pos)) {
		return nullptr;
	}
	const Vector3i block_pos_world = terrain_voxel_pos >> _block_size_po2;
	const Vector3i block_pos_grid = block_pos_world - _pass_input.grid_origin;
	const int block_loc = Vector3iUtil::get_zxy_index(block_pos_grid, _pass_input.grid_size);
	Block *block = _pass_input.grid[block_loc];
	if (block == nullptr) {
		return nullptr;
	}
	out_voxel_rpos = terrain_voxel_pos & _block_size_mask;
	return block;
}

// These methods never go alone, but may be used in others.
// They don't represent an edit, they only abstract the lower-level API
uint64_t VoxelToolMultipassGenerator::_get_voxel(Vector3i pos) const {
	Vector3i rpos;
	Block *block = get_block_and_relative_position(pos, rpos);
	if (block == nullptr) {
		return 0;
	}
	return block->voxels.get_voxel(rpos, _channel);
}

float VoxelToolMultipassGenerator::_get_voxel_f(Vector3i pos) const {
	Vector3i rpos;
	Block *block = get_block_and_relative_position(pos, rpos);
	if (block == nullptr) {
		return constants::SDF_FAR_OUTSIDE;
	}
	return block->voxels.get_voxel_f(rpos, _channel);
}

void VoxelToolMultipassGenerator::_set_voxel(Vector3i pos, uint64_t v) {
	Vector3i rpos;
	Block *block = get_block_and_relative_position(pos, rpos);
	if (block == nullptr) {
		return;
	}
	block->voxels.set_voxel(v, rpos, _channel);
}

void VoxelToolMultipassGenerator::_set_voxel_f(Vector3i pos, float v) {
	Vector3i rpos;
	Block *block = get_block_and_relative_position(pos, rpos);
	if (block == nullptr) {
		return;
	}
	block->voxels.set_voxel_f(v, rpos, _channel);
}

void VoxelToolMultipassGenerator::_post_edit(const Box3i &box) {
	// Nothing to do
}

Vector3i VoxelToolMultipassGenerator::get_editable_area_min() const {
	return _editable_voxel_box.position;
}

Vector3i VoxelToolMultipassGenerator::get_editable_area_max() const {
	return _editable_voxel_box.position + _editable_voxel_box.size;
}

Vector3i VoxelToolMultipassGenerator::get_main_area_min() const {
	return _pass_input.main_block_position << _block_size_po2;
}

Vector3i VoxelToolMultipassGenerator::get_main_area_max() const {
	return (_pass_input.main_block_position + Vector3i(1, _pass_input.grid_size.y, 1)) << _block_size_po2;
}

void VoxelToolMultipassGenerator::set_voxel_with_variant(Vector3i pos, uint64_t type_id, uint8_t variant_id) {
	Vector3i rpos;
	Block *block = get_block_and_relative_position(pos, rpos);
	if (block == nullptr) {
		return;
	}
	block->voxels.set_voxel(type_id, rpos, VoxelBuffer::CHANNEL_TYPE);
	block->voxels.set_voxel(variant_id, rpos, VoxelBuffer::CHANNEL_VARIANT);
}

void VoxelToolMultipassGenerator::fill_box_with_variant(
		Vector3i box_min,
		Vector3i box_max,
		uint64_t type_id,
		uint8_t variant_id
) {
	ZN_PROFILE_SCOPE();
	const Vector3i lo(
			math::min(box_min.x, box_max.x),
			math::min(box_min.y, box_max.y),
			math::min(box_min.z, box_max.z)
	);
	const Vector3i hi(
			math::max(box_min.x, box_max.x),
			math::max(box_min.y, box_max.y),
			math::max(box_min.z, box_max.z)
	);
	const Box3i req_box(lo, hi - lo + Vector3i(1, 1, 1));
	const Box3i clipped = req_box.clipped(_editable_voxel_box);
	if (clipped.is_empty()) {
		return;
	}

	const int bs = _pass_input.block_size;
	const Box3i bmin_box = clipped.downscaled(bs);
	bmin_box.for_each_cell([&](Vector3i bpos) {
		const Vector3i rbpos = bpos - _pass_input.grid_origin;
		const Vector3i gs = _pass_input.grid_size;
		if (rbpos.x < 0 || rbpos.y < 0 || rbpos.z < 0 || rbpos.x >= gs.x || rbpos.y >= gs.y || rbpos.z >= gs.z) {
			return;
		}
		const unsigned int loc = Vector3iUtil::get_zxy_index(rbpos, gs);
		Block *block = _pass_input.grid[loc];
		if (block == nullptr) {
			return;
		}
		const Vector3i block_origin = bpos << _block_size_po2;
		Box3i local_box = clipped.clipped(Box3i(block_origin, Vector3iUtil::create(bs)));
		local_box.position -= block_origin;
		const Vector3i local_max = local_box.position + local_box.size;
		block->voxels.fill_area(type_id, local_box.position, local_max, VoxelBuffer::CHANNEL_TYPE);
		block->voxels.fill_area(variant_id, local_box.position, local_max, VoxelBuffer::CHANNEL_VARIANT);
	});
}

void VoxelToolMultipassGenerator::paste_structure(
		Vector3i pos,
		Ref<godot::VoxelBuffer> p_src,
		uint8_t channels_mask,
		bool skip_air,
		bool only_replace_air
) {
	ZN_PROFILE_SCOPE();
	ZN_ASSERT_RETURN(p_src.is_valid());
	const VoxelBuffer &src = p_src->get_buffer();
	const Vector3i src_size = src.get_size();
	if (src_size.x <= 0 || src_size.y <= 0 || src_size.z <= 0) {
		return;
	}

	const Box3i dst_req(pos, src_size);
	const Box3i clipped = dst_req.clipped(_editable_voxel_box);
	if (clipped.is_empty()) {
		return;
	}

	const bool src_has_palette = src.has_block_palette();
	const StdVector<VoxelBuffer::PaletteEntry> &src_pal = src.get_block_palette();
	const bool copy_type = (channels_mask & (1 << VoxelBuffer::CHANNEL_TYPE)) != 0;
	const bool copy_variant = (channels_mask & (1 << VoxelBuffer::CHANNEL_VARIANT)) != 0;

	const SmallVector<uint8_t, VoxelBuffer::MAX_CHANNELS> extra_channels =
			VoxelBuffer::mask_to_channels_list(
					channels_mask & ~((1 << VoxelBuffer::CHANNEL_TYPE) | (1 << VoxelBuffer::CHANNEL_VARIANT))
			);

	static thread_local StdVector<uint32_t> s_pal_remap;

	const int bs = _pass_input.block_size;
	const Box3i block_box = clipped.downscaled(bs);
	block_box.for_each_cell([&](Vector3i bpos) {
		const Vector3i rbpos = bpos - _pass_input.grid_origin;
		const Vector3i gs = _pass_input.grid_size;
		if (rbpos.x < 0 || rbpos.y < 0 || rbpos.z < 0 || rbpos.x >= gs.x || rbpos.y >= gs.y || rbpos.z >= gs.z) {
			return;
		}
		const unsigned int loc = Vector3iUtil::get_zxy_index(rbpos, gs);
		Block *block = _pass_input.grid[loc];
		if (block == nullptr) {
			return;
		}

		VoxelBuffer &dst = block->voxels;
		const Vector3i block_origin = bpos << _block_size_po2;
		const Box3i dst_world_box = clipped.clipped(Box3i(block_origin, Vector3iUtil::create(bs)));
		const Vector3i dst_min = dst_world_box.position - block_origin;
		const Vector3i dst_max = dst_min + dst_world_box.size;
		const Vector3i src_offset = dst_world_box.position - pos;

		const bool dst_has_palette = dst.has_block_palette();
		bool use_remap = false;
		if (copy_type && (src_has_palette || dst_has_palette)) {
			if (src_has_palette) {
				dst.ensure_block_palette();
				s_pal_remap.resize(src_pal.size());
				s_pal_remap[0] = 0;
				for (size_t i = 1; i < src_pal.size(); ++i) {
					s_pal_remap[i] = dst.get_or_allocate_palette_entry(src_pal[i]);
				}
				use_remap = true;
			}
		}

		for (int z = dst_min.z; z < dst_max.z; ++z) {
			const int sz = src_offset.z + (z - dst_min.z);
			for (int x = dst_min.x; x < dst_max.x; ++x) {
				const int sx = src_offset.x + (x - dst_min.x);
				for (int y = dst_min.y; y < dst_max.y; ++y) {
					const int sy = src_offset.y + (y - dst_min.y);
					const uint64_t src_type_raw = src.get_voxel(sx, sy, sz, VoxelBuffer::CHANNEL_TYPE);
					if (skip_air && src_type_raw == 0) {
						continue;
					}
					if (only_replace_air) {
						if (dst.get_voxel(x, y, z, VoxelBuffer::CHANNEL_TYPE) != 0) {
							continue;
						}
					}
					if (copy_type) {
						uint64_t dst_type = src_type_raw;
						if (use_remap) {
							dst_type = (src_type_raw < s_pal_remap.size()) ? s_pal_remap[src_type_raw] : 0;
						} else if (dst.has_block_palette() && src_type_raw != 0) {
							VoxelBuffer::PaletteEntry entry;
							entry.legacy_id = static_cast<uint32_t>(src_type_raw);
							dst_type = dst.get_or_allocate_palette_entry(entry);
						}
						dst.set_voxel(dst_type, x, y, z, VoxelBuffer::CHANNEL_TYPE);
					}
					if (copy_variant) {
						dst.set_voxel(
								src.get_voxel(sx, sy, sz, VoxelBuffer::CHANNEL_VARIANT),
								x, y, z,
								VoxelBuffer::CHANNEL_VARIANT
						);
					}
					for (uint8_t ch : extra_channels) {
						dst.set_voxel(src.get_voxel(sx, sy, sz, ch), x, y, z, ch);
					}
				}
			}
		}
	});
}

void VoxelToolMultipassGenerator::_b_set_voxel_with_variant(Vector3i pos, int64_t type_id, int variant_id) {
	set_voxel_with_variant(pos, static_cast<uint64_t>(type_id), static_cast<uint8_t>(variant_id));
}

void VoxelToolMultipassGenerator::_b_fill_box_with_variant(
		Vector3i box_min,
		Vector3i box_max,
		int64_t type_id,
		int variant_id
) {
	fill_box_with_variant(box_min, box_max, static_cast<uint64_t>(type_id), static_cast<uint8_t>(variant_id));
}

void VoxelToolMultipassGenerator::do_path(Span<const Vector3> positions, Span<const float> radii) {
	struct GridAccess {
		PassInput *pass_input;
		unsigned int block_size_po2;
		inline VoxelBuffer *get_block(Vector3i bpos) {
			return get_pass_input_block(*pass_input, bpos);
		}
		inline unsigned int get_block_size_po2() const {
			return block_size_po2;
		}
	};

	ZN_PROFILE_SCOPE();
	ZN_ASSERT_RETURN(positions.size() >= 2);
	ZN_ASSERT_RETURN(positions.size() == radii.size());

	// TODO Increase margin a bit with smooth voxels?
	const int margin = 1;

	// Compute total bounding box

	const AABB total_aabb = get_path_aabb(positions, radii).grow(margin);
	const Box3i total_voxel_box(to_vec3i(math::floor(total_aabb.position)), to_vec3i(math::ceil(total_aabb.size)));
	const Box3i clipped_voxel_box = total_voxel_box.clipped(_editable_voxel_box);

	// Rasterize

	for (unsigned int point_index = 1; point_index < positions.size(); ++point_index) {
		// TODO Could run this in local space so we dont need doubles
		// TODO Apply terrain scale
		const Vector3 p0 = positions[point_index - 1];
		const Vector3 p1 = positions[point_index];

		const float r0 = radii[point_index - 1];
		const float r1 = radii[point_index];

		ops::DoShapeChunked<ops::SdfRoundCone, GridAccess> op;
		op.shape.cone.a = to_vec3f(p0);
		op.shape.cone.b = to_vec3f(p1);
		op.shape.cone.r1 = r0;
		op.shape.cone.r2 = r1;
		op.box = op.shape.get_box().padded(margin);

		if (!op.box.intersects(clipped_voxel_box)) {
			continue;
		}

		op.shape.cone.update();
		op.shape.sdf_scale = get_sdf_scale();
		op.block_access.pass_input = &_pass_input;
		op.block_access.block_size_po2 = _block_size_po2;
		op.mode = ops::Mode(get_mode());
		op.texture_params = _texture_params;
		op.blocky_value = _value;
		op.channel = get_channel();
		op.strength = get_sdf_strength();

		op();
	}
}

void VoxelToolMultipassGenerator::set_voxel_metadata(const Vector3i pos, const Variant &meta) {
	Vector3i rpos;
	Block *block = get_block_and_relative_position(pos, rpos);
	if (block == nullptr) {
		return;
	}
	godot::set_voxel_metadata(block->voxels, rpos, meta);
}

Variant VoxelToolMultipassGenerator::get_voxel_metadata(const Vector3i pos) const {
	Vector3i rpos;
	Block *block = get_block_and_relative_position(pos, rpos);
	if (block == nullptr) {
		return Variant();
	}
	return godot::get_voxel_metadata(block->voxels, rpos);
}

void VoxelToolMultipassGenerator::_bind_methods() {
	ClassDB::bind_method(D_METHOD("get_editable_area_min"), &VoxelToolMultipassGenerator::get_editable_area_min);
	ClassDB::bind_method(D_METHOD("get_editable_area_max"), &VoxelToolMultipassGenerator::get_editable_area_max);

	ClassDB::bind_method(D_METHOD("get_main_area_min"), &VoxelToolMultipassGenerator::get_main_area_min);
	ClassDB::bind_method(D_METHOD("get_main_area_max"), &VoxelToolMultipassGenerator::get_main_area_max);

	ClassDB::bind_method(
			D_METHOD("set_voxel_with_variant", "pos", "type_id", "variant_id"),
			&VoxelToolMultipassGenerator::_b_set_voxel_with_variant,
			DEFVAL(0)
	);
	ClassDB::bind_method(
			D_METHOD("fill_box_with_variant", "box_min", "box_max", "type_id", "variant_id"),
			&VoxelToolMultipassGenerator::_b_fill_box_with_variant,
			DEFVAL(0)
	);
	ClassDB::bind_method(
			D_METHOD("paste_structure", "pos", "voxels", "channels_mask", "skip_air", "only_replace_air"),
			&VoxelToolMultipassGenerator::paste_structure,
			DEFVAL(true),
			DEFVAL(false)
	);

	// ClassDB::bind_static_method(VoxelToolMultipassGenerator::get_class_static(),
	// 		D_METHOD("create_offline", "grid_origin_blocks", "grid_size_blocks", "main_block_position",
	// 				"block_size_po2"),
	// 		&VoxelToolMultipassGenerator::create_offline);
}

} // namespace zylann::voxel
