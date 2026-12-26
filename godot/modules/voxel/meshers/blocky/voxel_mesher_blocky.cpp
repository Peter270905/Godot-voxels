#include "voxel_mesher_blocky.h"
#include "../../constants/cube_tables.h"
#include "../../storage/voxel_buffer.h"
#include "../../storage/voxel_light.h"
#include "../../util/containers/span.h"
#include "../../util/godot/core/array.h"
#include "../../util/godot/core/packed_arrays.h"
#include "../../util/macros.h"
#include "../../util/math/conv.h"
#include "../../util/math/funcs.h"
// TODO GDX: String has no `operator+=`
#include "../../util/containers/container_funcs.h"
#include "../../util/godot/core/string.h"
#include "../../util/profiling.h"
#include "blocky_fluids_meshing_impl.h"
#include "blocky_lod_skirts.h"
#include "blocky_shadow_occluders.h"

#ifdef ZN_GODOT
#include "../../util/godot/core/class_db.h"
#endif

using namespace zylann::godot;

namespace zylann::voxel {

namespace blocky {

inline bool contributes_to_ao(const BakedLibrary &lib, uint32_t voxel_id) {
	if (voxel_id < lib.models.size()) {
		const BakedModel &t = lib.models[voxel_id];
		return t.contributes_to_ao;
	}
	return true;
}

inline bool contributes_light_sample(const BakedLibrary &lib, uint32_t voxel_id) {
	if (voxel_id == 0) {
		return true;
	}
	if (voxel_id < lib.models.size()) {
		const BakedModel &t = lib.models[voxel_id];
		return !t.contributes_to_ao && (t.light_filter < 15 || t.light_emission > 0);
	}
	return false;
}

StdVector<int> &get_tls_index_offsets() {
	static thread_local StdVector<int> tls_index_offsets;
	return tls_index_offsets;
}

inline void append_uv2_for_vertices(
		VoxelMesherBlocky::Arrays &arrays,
		const unsigned int pre_vertex_count,
		const unsigned int added_vertex_count,
		const int32_t texture_layer
) {
	if (texture_layer < 0 && arrays.uv2s.empty()) {
		return;
	}
	if (arrays.uv2s.size() < pre_vertex_count) {
		arrays.uv2s.resize(pre_vertex_count, Vector2f(-1.0f, 0.0f));
	}
	arrays.uv2s.resize(pre_vertex_count + added_vertex_count, Vector2f(static_cast<float>(texture_layer), 0.0f));
}

inline void append_custom0_uniform_for_vertices(
		VoxelMesherBlocky::Arrays &arrays,
		const unsigned int pre_vertex_count,
		const unsigned int added_vertex_count,
		const uint8_t r,
		const uint8_t g,
		const uint8_t b
) {
	const size_t pre_bytes = pre_vertex_count * 4;
	if (arrays.custom0.size() < pre_bytes) {
		const size_t old_size = arrays.custom0.size();
		arrays.custom0.resize(pre_bytes, 0);
		for (size_t k = old_size + 3; k < pre_bytes; k += 4) {
			arrays.custom0[k] = 255;
		}
	}
	arrays.custom0.resize(pre_bytes + added_vertex_count * 4);
	uint8_t *w = arrays.custom0.data() + pre_bytes;
	for (unsigned int i = 0; i < added_vertex_count; ++i) {
		w[i * 4 + 0] = r;
		w[i * 4 + 1] = g;
		w[i * 4 + 2] = b;
		w[i * 4 + 3] = 255;
	}
}

void emit_pipe_arm(
		VoxelMesherBlocky::Arrays &arrays,
		int &index_offset,
		VoxelMesher::Output::CollisionSurface *collision_surface,
		int &collision_index_offset,
		const Vector3f pos,
		const unsigned int side,
		const float radius,
		const Color arm_color,
		const int32_t texture_layer,
		const bool collision_enabled,
		const bool emit_tangents,
		const bool emit_colored_light = false,
		const uint8_t light_r = 0,
		const uint8_t light_g = 0,
		const uint8_t light_b = 0
) {
	const float c0 = 0.5f - radius;
	const float c1 = 0.5f + radius;
	Vector3f bmin(c0, c0, c0);
	Vector3f bmax(c1, c1, c1);

	switch (side) {
		case Cube::SIDE_POSITIVE_X:
			bmin.x = c1;
			bmax.x = 1.0f;
			break;
		case Cube::SIDE_NEGATIVE_X:
			bmin.x = 0.0f;
			bmax.x = c0;
			break;
		case Cube::SIDE_NEGATIVE_Y:
			bmin.y = 0.0f;
			bmax.y = c0;
			break;
		case Cube::SIDE_POSITIVE_Y:
			bmin.y = c1;
			bmax.y = 1.0f;
			break;
		case Cube::SIDE_NEGATIVE_Z:
			bmin.z = 0.0f;
			bmax.z = c0;
			break;
		case Cube::SIDE_POSITIVE_Z:
			bmin.z = c1;
			bmax.z = 1.0f;
			break;
		default:
			return;
	}

	const Vector3f bsize = bmax - bmin;
	const unsigned int opp_side = Cube::g_opposite_side[side];
	static const Vector2f quad_uvs[4] = {
		Vector2f(0.0f, 1.0f),
		Vector2f(1.0f, 1.0f),
		Vector2f(1.0f, 0.0f),
		Vector2f(0.0f, 0.0f),
	};

	for (unsigned int face = 0; face < Cube::SIDE_COUNT; ++face) {
		if (face == side || face == opp_side) {
			continue;
		}
		const unsigned int pre_verts = arrays.positions.size();
		const Vector3f normal = to_vec3f(Cube::g_side_normals[face]);

		for (unsigned int j = 0; j < 4; ++j) {
			const Vector3f corner = Cube::g_corner_position[Cube::g_side_corners[face][j]];
			const Vector3f lp(
					bmin.x + bsize.x * corner.x,
					bmin.y + bsize.y * corner.y,
					bmin.z + bsize.z * corner.z
			);
			arrays.positions.push_back(pos + lp);
			arrays.normals.push_back(normal);
			arrays.uvs.push_back(quad_uvs[j]);
			arrays.colors.push_back(arm_color);
		}
		if (emit_tangents || !arrays.tangents.empty()) {
			if (arrays.tangents.size() < pre_verts * 4) {
				arrays.tangents.resize(pre_verts * 4, 0.0f);
			}
			for (unsigned int j = 0; j < 4; ++j) {
				arrays.tangents.push_back(Cube::g_side_tangents[face][0]);
				arrays.tangents.push_back(Cube::g_side_tangents[face][1]);
				arrays.tangents.push_back(Cube::g_side_tangents[face][2]);
				arrays.tangents.push_back(Cube::g_side_tangents[face][3]);
			}
		}
		for (unsigned int k = 0; k < 6; ++k) {
			arrays.indices.push_back(index_offset + Cube::g_side_quad_triangles[face][k]);
		}
		append_uv2_for_vertices(arrays, pre_verts, 4, texture_layer);
		if (emit_colored_light) {
			append_custom0_uniform_for_vertices(arrays, pre_verts, 4, light_r, light_g, light_b);
		}
		index_offset += 4;

		if (collision_surface != nullptr && collision_enabled) {
			for (unsigned int j = 0; j < 4; ++j) {
				const Vector3f corner = Cube::g_corner_position[Cube::g_side_corners[face][j]];
				const Vector3f lp(
						bmin.x + bsize.x * corner.x,
						bmin.y + bsize.y * corner.y,
						bmin.z + bsize.z * corner.z
				);
				collision_surface->positions.push_back(pos + lp);
			}
			for (unsigned int k = 0; k < 6; ++k) {
				collision_surface->indices.push_back(collision_index_offset + Cube::g_side_quad_triangles[face][k]);
			}
			collision_index_offset += 4;
		}
	}
}

template <typename Type_T>
void generate_mesh(
		StdVector<VoxelMesherBlocky::Arrays> &out_arrays_per_material,
		VoxelMesher::Output::CollisionSurface *collision_surface,
		const Span<const Type_T> type_buffer,
		const Span<const uint8_t> variant_buffer,
		const uint8_t uniform_variant,
		const Span<const uint8_t> light_buffer,
		const uint8_t uniform_light,
		const bool has_light_data,
		const Span<const uint16_t> light_color_buffer,
		const uint16_t uniform_light_color,
		const bool has_colored_light_data,
		const Vector3i block_size,
		const BakedLibrary &library,
		const bool bake_occlusion,
		const float baked_occlusion_darkness,
		const TintSampler tint_sampler
) {
	// TODO Optimization: not sure if this mandates a template function. There is so much more happening in this
	// function other than reading voxels, although reading is on the hottest path. It needs to be profiled. If
	// changing makes no difference, we could use a function pointer or switch inside instead to reduce executable size.

	ERR_FAIL_COND(
			block_size.x < static_cast<int>(2 * VoxelMesherBlocky::PADDING) ||
			block_size.y < static_cast<int>(2 * VoxelMesherBlocky::PADDING) ||
			block_size.z < static_cast<int>(2 * VoxelMesherBlocky::PADDING)
	);

	// Build lookup tables so to speed up voxel access.
	// These are values to add to an address in order to get given neighbor.

	const int row_size = block_size.y;
	const int deck_size = block_size.x * row_size;

	auto get_light_at = [&](int idx) -> uint8_t {
		if (!has_light_data) {
			return 0;
		}
		if (light_buffer.size() > 0) {
			return light_buffer[idx];
		}
		return uniform_light;
	};

	auto get_light_color_at = [&](int idx) -> uint16_t {
		if (!has_colored_light_data) {
			return 0;
		}
		if (light_color_buffer.size() > 0) {
			return light_color_buffer[idx];
		}
		return uniform_light_color;
	};

	auto get_variant_at = [&](int idx) -> uint8_t {
		if (variant_buffer.size() > 0) {
			return variant_buffer[idx];
		}
		return uniform_variant;
	};

	// Data must be padded, hence the off-by-one
	const Vector3i min = Vector3iUtil::create(VoxelMesherBlocky::PADDING);
	const Vector3i max = block_size - Vector3iUtil::create(VoxelMesherBlocky::PADDING);

	StdVector<int> &index_offsets = get_tls_index_offsets();
	index_offsets.clear();
	index_offsets.resize(out_arrays_per_material.size(), 0);

	int collision_surface_index_offset = 0;

	FixedArray<int, Cube::SIDE_COUNT> side_neighbor_lut;
	side_neighbor_lut[Cube::SIDE_LEFT] = row_size;
	side_neighbor_lut[Cube::SIDE_RIGHT] = -row_size;
	side_neighbor_lut[Cube::SIDE_BACK] = -deck_size;
	side_neighbor_lut[Cube::SIDE_FRONT] = deck_size;
	side_neighbor_lut[Cube::SIDE_BOTTOM] = -1;
	side_neighbor_lut[Cube::SIDE_TOP] = 1;

	FixedArray<int, Cube::EDGE_COUNT> edge_neighbor_lut;
	edge_neighbor_lut[Cube::EDGE_BOTTOM_BACK] =
			side_neighbor_lut[Cube::SIDE_BOTTOM] + side_neighbor_lut[Cube::SIDE_BACK];
	edge_neighbor_lut[Cube::EDGE_BOTTOM_FRONT] =
			side_neighbor_lut[Cube::SIDE_BOTTOM] + side_neighbor_lut[Cube::SIDE_FRONT];
	edge_neighbor_lut[Cube::EDGE_BOTTOM_LEFT] =
			side_neighbor_lut[Cube::SIDE_BOTTOM] + side_neighbor_lut[Cube::SIDE_LEFT];
	edge_neighbor_lut[Cube::EDGE_BOTTOM_RIGHT] =
			side_neighbor_lut[Cube::SIDE_BOTTOM] + side_neighbor_lut[Cube::SIDE_RIGHT];
	edge_neighbor_lut[Cube::EDGE_BACK_LEFT] = side_neighbor_lut[Cube::SIDE_BACK] + side_neighbor_lut[Cube::SIDE_LEFT];
	edge_neighbor_lut[Cube::EDGE_BACK_RIGHT] = side_neighbor_lut[Cube::SIDE_BACK] + side_neighbor_lut[Cube::SIDE_RIGHT];
	edge_neighbor_lut[Cube::EDGE_FRONT_LEFT] = side_neighbor_lut[Cube::SIDE_FRONT] + side_neighbor_lut[Cube::SIDE_LEFT];
	edge_neighbor_lut[Cube::EDGE_FRONT_RIGHT] =
			side_neighbor_lut[Cube::SIDE_FRONT] + side_neighbor_lut[Cube::SIDE_RIGHT];
	edge_neighbor_lut[Cube::EDGE_TOP_BACK] = side_neighbor_lut[Cube::SIDE_TOP] + side_neighbor_lut[Cube::SIDE_BACK];
	edge_neighbor_lut[Cube::EDGE_TOP_FRONT] = side_neighbor_lut[Cube::SIDE_TOP] + side_neighbor_lut[Cube::SIDE_FRONT];
	edge_neighbor_lut[Cube::EDGE_TOP_LEFT] = side_neighbor_lut[Cube::SIDE_TOP] + side_neighbor_lut[Cube::SIDE_LEFT];
	edge_neighbor_lut[Cube::EDGE_TOP_RIGHT] = side_neighbor_lut[Cube::SIDE_TOP] + side_neighbor_lut[Cube::SIDE_RIGHT];

	FixedArray<int, Cube::CORNER_COUNT> corner_neighbor_lut;

	corner_neighbor_lut[Cube::CORNER_BOTTOM_BACK_LEFT] = side_neighbor_lut[Cube::SIDE_BOTTOM] +
			side_neighbor_lut[Cube::SIDE_BACK] + side_neighbor_lut[Cube::SIDE_LEFT];

	corner_neighbor_lut[Cube::CORNER_BOTTOM_BACK_RIGHT] = side_neighbor_lut[Cube::SIDE_BOTTOM] +
			side_neighbor_lut[Cube::SIDE_BACK] + side_neighbor_lut[Cube::SIDE_RIGHT];

	corner_neighbor_lut[Cube::CORNER_BOTTOM_FRONT_RIGHT] = side_neighbor_lut[Cube::SIDE_BOTTOM] +
			side_neighbor_lut[Cube::SIDE_FRONT] + side_neighbor_lut[Cube::SIDE_RIGHT];

	corner_neighbor_lut[Cube::CORNER_BOTTOM_FRONT_LEFT] = side_neighbor_lut[Cube::SIDE_BOTTOM] +
			side_neighbor_lut[Cube::SIDE_FRONT] + side_neighbor_lut[Cube::SIDE_LEFT];

	corner_neighbor_lut[Cube::CORNER_TOP_BACK_LEFT] =
			side_neighbor_lut[Cube::SIDE_TOP] + side_neighbor_lut[Cube::SIDE_BACK] + side_neighbor_lut[Cube::SIDE_LEFT];

	corner_neighbor_lut[Cube::CORNER_TOP_BACK_RIGHT] = side_neighbor_lut[Cube::SIDE_TOP] +
			side_neighbor_lut[Cube::SIDE_BACK] + side_neighbor_lut[Cube::SIDE_RIGHT];

	corner_neighbor_lut[Cube::CORNER_TOP_FRONT_RIGHT] = side_neighbor_lut[Cube::SIDE_TOP] +
			side_neighbor_lut[Cube::SIDE_FRONT] + side_neighbor_lut[Cube::SIDE_RIGHT];

	corner_neighbor_lut[Cube::CORNER_TOP_FRONT_LEFT] = side_neighbor_lut[Cube::SIDE_TOP] +
			side_neighbor_lut[Cube::SIDE_FRONT] + side_neighbor_lut[Cube::SIDE_LEFT];

	// uint64_t time_prep = Time::get_singleton()->get_ticks_usec() - time_before;
	// time_before = Time::get_singleton()->get_ticks_usec();

	for (unsigned int z = min.z; z < (unsigned int)max.z; ++z) {
		for (unsigned int x = min.x; x < (unsigned int)max.x; ++x) {
			for (unsigned int y = min.y; y < (unsigned int)max.y; ++y) {
				// min and max are chosen such that you can visit 1 neighbor away from the current voxel without size
				// check

				const unsigned int voxel_index = y + x * row_size + z * deck_size;
				const unsigned int voxel_id = type_buffer[voxel_index];

				// TODO Don't assume air is 0?
				if (voxel_id == AIR_ID || !library.has_model(voxel_id)) {
					continue;
				}

				const BakedModel &voxel = library.get_model(voxel_id, get_variant_at(voxel_index));
				const BakedModel::Model &model = voxel.model;

				// Calculate visibility of sides
				uint32_t visible_sides_mask = 0;
				for (unsigned int side = 0; side < Cube::SIDE_COUNT; ++side) {
					if ((model.empty_sides_mask & (1 << side)) != 0) {
						// This side is empty
						continue;
					}

					const int neighbor_idx = voxel_index + side_neighbor_lut[side];
					const uint32_t neighbor_voxel_id = type_buffer[neighbor_idx];

					// Invalid voxels are treated like air
					if (neighbor_voxel_id < library.models.size()) {
						const BakedModel &other_vt = library.get_model(neighbor_voxel_id, get_variant_at(neighbor_idx));
						if (!is_face_visible_regardless_of_shape(voxel, other_vt)) {
							// Visibility depends on the shape
							if (!is_face_visible_according_to_shape(library, voxel, other_vt, side)) {
								// Completely occluded
								continue;
							}
						}
					}

					visible_sides_mask |= (1 << side);
				}

				uint8_t model_surface_count = model.surface_count;

				Span<const BakedModel::Surface> model_surfaces = to_span(model.surfaces);

				const FixedArray<FixedArray<BakedModel::SideSurface, MAX_SURFACES>, Cube::SIDE_COUNT>
						*model_sides_surfaces = &model.sides_surfaces;

				// Hybrid approach: extract cube faces and decimate those that aren't visible,
				// and still allow voxels to have geometry that is not a cube.

				if (voxel.fluid_index != NULL_FLUID_INDEX) {
					if (!generate_fluid_model(
								voxel,
								type_buffer,
								voxel_index,
								1,
								row_size,
								deck_size,
								visible_sides_mask,
								library,
								model_surfaces,
								model_sides_surfaces
						)) {
						continue;
					}
					model_surface_count = 1;
				}

				const Color modulate_color = voxel.color * tint_sampler.evaluate(Vector3i(x, y, z));

				// Sides
				for (unsigned int side = 0; side < Cube::SIDE_COUNT; ++side) {
					if ((visible_sides_mask & (1 << side)) == 0) {
						// This side is culled
						continue;
					}

					const int neighbor_voxel_index = voxel_index + side_neighbor_lut[side];

					// By default we render the whole side if we consider it visible
					const FixedArray<BakedModel::SideSurface, MAX_SURFACES> *side_surfaces =
							&((*model_sides_surfaces)[side]);

					// Might be only partially visible
					if (voxel.cutout_sides_enabled) {
						const uint32_t neighbor_voxel_id = type_buffer[neighbor_voxel_index];

						// Invalid voxels are treated like air
						if (neighbor_voxel_id < library.models.size()) {
							const BakedModel &other_vt = library.get_model(neighbor_voxel_id, get_variant_at(neighbor_voxel_index));

							const StdUnorderedMap<uint32_t, FixedArray<BakedModel::SideSurface, MAX_SURFACES>>
									&cutout_side_surfaces_by_neighbor_shape = model.cutout_side_surfaces[side];

							const unsigned int neighbor_shape_id =
									other_vt.model.side_pattern_indices[Cube::g_opposite_side[side]];

							// That's a hashmap lookup on a hot path. Cutting out sides like this should be used
							// sparsely if possible.
							// Unfortunately, use cases include certain water styles, which means oceans...
							// Eventually we should provide another approach for these
							auto it = cutout_side_surfaces_by_neighbor_shape.find(neighbor_shape_id);

							if (it != cutout_side_surfaces_by_neighbor_shape.end()) {
								// Use pre-cut side instead
								side_surfaces = &it->second;
							}
						}
					}

					// The face is visible

					int8_t shaded_corner[8] = { 0 };

					if (bake_occlusion) {
						// Combinatory solution for
						// https://0fps.net/2013/07/03/ambient-occlusion-for-minecraft-like-worlds/ (inverted)
						//	function vertexAO(side1, side2, corner) {
						//	  if(side1 && side2) {
						//		return 0
						//	  }
						//	  return 3 - (side1 + side2 + corner)
						//	}

						for (unsigned int j = 0; j < 4; ++j) {
							const unsigned int edge = Cube::g_side_edges[side][j];
							const int edge_neighbor_id = type_buffer[voxel_index + edge_neighbor_lut[edge]];
							if (contributes_to_ao(library, edge_neighbor_id)) {
								++shaded_corner[Cube::g_edge_corners[edge][0]];
								++shaded_corner[Cube::g_edge_corners[edge][1]];
							}
						}
						for (unsigned int j = 0; j < 4; ++j) {
							const unsigned int corner = Cube::g_side_corners[side][j];
							if (shaded_corner[corner] == 2) {
								shaded_corner[corner] = 3;
							} else {
								const int corner_neigbor_id = type_buffer[voxel_index + corner_neighbor_lut[corner]];
								if (contributes_to_ao(library, corner_neigbor_id)) {
									++shaded_corner[corner];
								}
							}
						}
					}

					float corner_sun[8] = { 0.0f };
					float corner_block[8] = { 0.0f };
					float corner_r[8] = { 0.0f };
					float corner_g[8] = { 0.0f };
					float corner_b[8] = { 0.0f };

					if (has_light_data) {
						const uint8_t face_light = get_light_at(neighbor_voxel_index);
						const int face_sun = VoxelLight::get_sun(face_light);
						const int face_block = VoxelLight::get_block(face_light);
						const uint16_t face_rgb = get_light_color_at(neighbor_voxel_index);
						const int face_r = VoxelLightColor::get_r(face_rgb);
						const int face_g = VoxelLightColor::get_g(face_rgb);
						const int face_b = VoxelLightColor::get_b(face_rgb);

						int corner_sun_sum[8];
						int corner_block_sum[8];
						int corner_r_sum[8];
						int corner_g_sum[8];
						int corner_b_sum[8];
						int corner_count[8];

						for (unsigned int j = 0; j < 4; ++j) {
							const unsigned int corner = Cube::g_side_corners[side][j];
							corner_sun_sum[corner] = face_sun;
							corner_block_sum[corner] = face_block;
							corner_r_sum[corner] = face_r;
							corner_g_sum[corner] = face_g;
							corner_b_sum[corner] = face_b;
							corner_count[corner] = 1;
						}

						for (unsigned int j = 0; j < 4; ++j) {
							const unsigned int edge = Cube::g_side_edges[side][j];
							const int edge_idx = voxel_index + edge_neighbor_lut[edge];
							const int edge_neighbor_id = type_buffer[edge_idx];
							if (contributes_light_sample(library, edge_neighbor_id)) {
								const uint8_t elight = get_light_at(edge_idx);
								const int esun = VoxelLight::get_sun(elight);
								const int eblock = VoxelLight::get_block(elight);
								const unsigned int c0 = Cube::g_edge_corners[edge][0];
								const unsigned int c1 = Cube::g_edge_corners[edge][1];
								corner_sun_sum[c0] += esun;
								corner_block_sum[c0] += eblock;
								corner_count[c0] += 1;
								corner_sun_sum[c1] += esun;
								corner_block_sum[c1] += eblock;
								corner_count[c1] += 1;
								if (has_colored_light_data) {
									const uint16_t ergb = get_light_color_at(edge_idx);
									const int er = VoxelLightColor::get_r(ergb);
									const int eg = VoxelLightColor::get_g(ergb);
									const int eb = VoxelLightColor::get_b(ergb);
									corner_r_sum[c0] += er;
									corner_g_sum[c0] += eg;
									corner_b_sum[c0] += eb;
									corner_r_sum[c1] += er;
									corner_g_sum[c1] += eg;
									corner_b_sum[c1] += eb;
								}
							}
						}

						for (unsigned int j = 0; j < 4; ++j) {
							const unsigned int corner = Cube::g_side_corners[side][j];
							if (shaded_corner[corner] < 2) {
								const int corner_idx = voxel_index + corner_neighbor_lut[corner];
								const int corner_neighbor_id = type_buffer[corner_idx];
								if (contributes_light_sample(library, corner_neighbor_id)) {
									const uint8_t clight = get_light_at(corner_idx);
									corner_sun_sum[corner] += VoxelLight::get_sun(clight);
									corner_block_sum[corner] += VoxelLight::get_block(clight);
									if (has_colored_light_data) {
										const uint16_t crgb = get_light_color_at(corner_idx);
										corner_r_sum[corner] += VoxelLightColor::get_r(crgb);
										corner_g_sum[corner] += VoxelLightColor::get_g(crgb);
										corner_b_sum[corner] += VoxelLightColor::get_b(crgb);
									}
									corner_count[corner] += 1;
								}
							}
							const float inv_denom = 1.0f / (static_cast<float>(corner_count[corner]) * 15.0f);
							corner_sun[corner] = static_cast<float>(corner_sun_sum[corner]) * inv_denom;
							corner_block[corner] = static_cast<float>(corner_block_sum[corner]) * inv_denom;
							if (has_colored_light_data) {
								corner_r[corner] = static_cast<float>(corner_r_sum[corner]) * inv_denom;
								corner_g[corner] = static_cast<float>(corner_g_sum[corner]) * inv_denom;
								corner_b[corner] = static_cast<float>(corner_b_sum[corner]) * inv_denom;
							}
						}
					}

					// Subtracting 1 because the data is padded
					const Vector3f pos(x - 1, y - 1, z - 1);

					// TODO Move this into a function
					for (unsigned int surface_index = 0; surface_index < model_surface_count; ++surface_index) {
						const BakedModel::Surface &surface = model_surfaces[surface_index];

						VoxelMesherBlocky::Arrays &arrays = out_arrays_per_material[surface.material_id];

						ZN_ASSERT(surface.material_id < index_offsets.size());
						int &index_offset = index_offsets[surface.material_id];

						const BakedModel::SideSurface &side_surface = (*side_surfaces)[surface_index];

						const StdVector<Vector3f> &side_positions = side_surface.positions;
						const unsigned int vertex_count = side_surface.positions.size();

						const StdVector<Vector2f> &side_uvs = side_surface.uvs;
						const StdVector<float> &side_tangents = side_surface.tangents;

						// Append vertices of the faces in one go, don't use push_back
						const unsigned int pre_side_vertices = arrays.positions.size();

						{
							const int append_index = arrays.positions.size();
							arrays.positions.resize(arrays.positions.size() + vertex_count);
							Vector3f *w = arrays.positions.data() + append_index;
							for (unsigned int i = 0; i < vertex_count; ++i) {
								w[i] = side_positions[i] + pos;
							}
						}

						{
							const int append_index = arrays.uvs.size();
							arrays.uvs.resize(arrays.uvs.size() + vertex_count);
							memcpy(arrays.uvs.data() + append_index, side_uvs.data(), vertex_count * sizeof(Vector2f));
						}

						if (side_tangents.size() > 0) {
							const int append_index = arrays.tangents.size();
							arrays.tangents.resize(arrays.tangents.size() + vertex_count * 4);
							memcpy(arrays.tangents.data() + append_index,
								   side_tangents.data(),
								   (vertex_count * 4) * sizeof(float));
						}

						{
							const int append_index = arrays.normals.size();
							arrays.normals.resize(arrays.normals.size() + vertex_count);
							Vector3f *w = arrays.normals.data() + append_index;
							for (unsigned int i = 0; i < vertex_count; ++i) {
								w[i] = to_vec3f(Cube::g_side_normals[side]);
							}
						}

						{
							const int append_index = arrays.colors.size();
							arrays.colors.resize(arrays.colors.size() + vertex_count);
							Color *w = arrays.colors.data() + append_index;

							for (unsigned int i = 0; i < vertex_count; ++i) {
								const Vector3f vertex_pos = side_positions[i];

								float shade = 0;
								float v_sun = 0.0f;
								float v_block = 0.0f;
								float weight_sum = 0.0f;

								for (unsigned int j = 0; j < 4; ++j) {
									const unsigned int corner = Cube::g_side_corners[side][j];
									float k = 1.0f - math::distance_squared(Cube::g_corner_position[corner], vertex_pos);
									if (k < 0.0f) {
										k = 0.0f;
									}

									if (bake_occlusion && shaded_corner[corner] != 0) {
										const float s = baked_occlusion_darkness *
												static_cast<float>(shaded_corner[corner]) * k;
										if (s > shade) {
											shade = s;
										}
									}

									if (has_light_data) {
										v_sun += corner_sun[corner] * k;
										v_block += corner_block[corner] * k;
										weight_sum += k;
									}
								}

								const float gs = 1.0f - shade;

								if (has_light_data) {
									if (weight_sum > 0.0001f) {
										v_sun /= weight_sum;
										v_block /= weight_sum;
									} else {
										const uint8_t face_light = get_light_at(neighbor_voxel_index);
										v_sun = VoxelLight::to_float(VoxelLight::get_sun(face_light));
										v_block = VoxelLight::to_float(VoxelLight::get_block(face_light));
									}
									w[i] = Color(v_sun, v_block, gs, 1.0f) * modulate_color;
								} else if (bake_occlusion) {
									w[i] = Color(gs, gs, gs, 1.0f) * modulate_color;
								} else {
									w[i] = modulate_color;
								}
							}
						}

						const StdVector<int> &side_indices = side_surface.indices;
						const unsigned int index_count = side_indices.size();

						{
							int i = arrays.indices.size();
							arrays.indices.resize(arrays.indices.size() + index_count);
							int *w = arrays.indices.data();
							for (unsigned int j = 0; j < index_count; ++j) {
								w[i + j] = index_offset + side_indices[j];
							}

							// Flip quad diagonal when diagonal anisotropy causes dark triangle artifacts (Minecraft AO fix)
							if (vertex_count == 4 && index_count == 6 && (bake_occlusion || has_light_data)) {
								int counts[4] = { 0, 0, 0, 0 };
								bool valid_quad = true;
								for (unsigned int j = 0; j < 6; ++j) {
									const int v_idx = side_indices[j];
									if (v_idx < 0 || v_idx >= 4) {
										valid_quad = false;
										break;
									}
									++counts[v_idx];
								}
								if (valid_quad) {
									int diag[2] = { -1, -1 };
									int opp[2] = { -1, -1 };
									int d_n = 0;
									int o_n = 0;
									for (int v = 0; v < 4; ++v) {
										if (counts[v] == 2 && d_n < 2) {
											diag[d_n++] = v;
										} else if (counts[v] == 1 && o_n < 2) {
											opp[o_n++] = v;
										}
									}
									if (d_n == 2 && o_n == 2) {
										const Color *vc = arrays.colors.data() + (arrays.colors.size() - 4);
										auto vert_score = [&](int idx) -> float {
											const Color &c = vc[idx];
											if (has_light_data) {
												return (c.r + c.g) * 0.5f + c.b * 0.85f;
											}
											return c.r;
										};
										if (vert_score(diag[0]) + vert_score(diag[1]) + 0.001f <
												vert_score(opp[0]) + vert_score(opp[1])) {
											int t0[3] = { side_indices[0], side_indices[1], side_indices[2] };
											int t1[3] = { side_indices[3], side_indices[4], side_indices[5] };
											int u0 = -1;
											int u1 = -1;
											for (int k = 0; k < 3; ++k) {
												if (t0[k] == opp[0] || t0[k] == opp[1]) {
													u0 = k;
												}
												if (t1[k] == opp[0] || t1[k] == opp[1]) {
													u1 = k;
												}
											}
											if (u0 >= 0 && u1 >= 0 && t0[u0] != t1[u1]) {
												const int other_opp_0 = t1[u1];
												const int other_opp_1 = t0[u0];
												t0[(u0 + 2) % 3] = other_opp_0;
												t1[(u1 + 2) % 3] = other_opp_1;
												for (int k = 0; k < 3; ++k) {
													w[i + k] = index_offset + t0[k];
													w[i + 3 + k] = index_offset + t1[k];
												}
											}
										}
									}
								}
							}
						}

						if (collision_surface != nullptr && surface.collision_enabled) {
							StdVector<Vector3f> &dst_positions = collision_surface->positions;
							StdVector<int> &dst_indices = collision_surface->indices;

							{
								const unsigned int append_index = dst_positions.size();
								dst_positions.resize(dst_positions.size() + vertex_count);
								Vector3f *w = dst_positions.data() + append_index;
								for (unsigned int i = 0; i < vertex_count; ++i) {
									w[i] = side_positions[i] + pos;
								}
							}

							{
								int i = dst_indices.size();
								dst_indices.resize(dst_indices.size() + index_count);
								int *w = dst_indices.data();
								for (unsigned int j = 0; j < index_count; ++j) {
									w[i++] = collision_surface_index_offset + side_indices[j];
								}
							}

							collision_surface_index_offset += vertex_count;
						}

						append_uv2_for_vertices(arrays, pre_side_vertices, vertex_count, voxel.texture_layer);
						if (has_colored_light_data) {
							const size_t pre_bytes = pre_side_vertices * 4;
							if (arrays.custom0.size() < pre_bytes) {
								const size_t old_size = arrays.custom0.size();
								arrays.custom0.resize(pre_bytes, 0);
								for (size_t k = old_size + 3; k < pre_bytes; k += 4) {
									arrays.custom0[k] = 255;
								}
							}
							arrays.custom0.resize(pre_bytes + vertex_count * 4);
							uint8_t *cw = arrays.custom0.data() + pre_bytes;
							const uint16_t face_rgb = get_light_color_at(neighbor_voxel_index);
							for (unsigned int j = 0; j < vertex_count; ++j) {
								const Vector3f p = side_positions[j];
								float vr = 0.0f;
								float vg = 0.0f;
								float vb = 0.0f;
								float wsum = 0.0f;
								for (unsigned int c = 0; c < 4; ++c) {
									const unsigned int corner = Cube::g_side_corners[side][c];
									const Vector3f corner_pos = Cube::g_corner_position[corner];
									const Vector3f d = p - corner_pos;
									const float dx = 1.0f - Math::abs(d.x);
									const float dy = 1.0f - Math::abs(d.y);
									const float dz = 1.0f - Math::abs(d.z);
									const float k = math::max(0.0f, dx * dy * dz);
									vr += corner_r[corner] * k;
									vg += corner_g[corner] * k;
									vb += corner_b[corner] * k;
									wsum += k;
								}
								if (wsum > 0.0001f) {
									vr /= wsum;
									vg /= wsum;
									vb /= wsum;
								} else {
									vr = VoxelLight::to_float(VoxelLightColor::get_r(face_rgb));
									vg = VoxelLight::to_float(VoxelLightColor::get_g(face_rgb));
									vb = VoxelLight::to_float(VoxelLightColor::get_b(face_rgb));
								}
								cw[j * 4 + 0] = static_cast<uint8_t>(math::clamp(int(Math::round(vr * 255.0f)), 0, 255));
								cw[j * 4 + 1] = static_cast<uint8_t>(math::clamp(int(Math::round(vg * 255.0f)), 0, 255));
								cw[j * 4 + 2] = static_cast<uint8_t>(math::clamp(int(Math::round(vb * 255.0f)), 0, 255));
								cw[j * 4 + 3] = 255;
							}
						}
						index_offset += vertex_count;
					}
				}

				// Inside
				for (unsigned int surface_index = 0; surface_index < model_surface_count; ++surface_index) {
					const BakedModel::Surface &surface = model_surfaces[surface_index];
					if (surface.positions.size() == 0) {
						continue;
					}
					// TODO Get rid of push_backs

					VoxelMesherBlocky::Arrays &arrays = out_arrays_per_material[surface.material_id];
					const unsigned int pre_inside_vertices = arrays.positions.size();

					ZN_ASSERT(surface.material_id < index_offsets.size());
					int &index_offset = index_offsets[surface.material_id];

					const StdVector<Vector3f> &positions = surface.positions;
					const unsigned int vertex_count = positions.size();

					const StdVector<Vector3f> &normals = surface.normals;
					const StdVector<Vector2f> &uvs = surface.uvs;
					const StdVector<float> &tangents = surface.tangents;

					const Vector3f pos(x - 1, y - 1, z - 1);

					if (tangents.size() > 0) {
						const int append_index = arrays.tangents.size();
						arrays.tangents.resize(arrays.tangents.size() + vertex_count * 4);
						memcpy(arrays.tangents.data() + append_index,
							   tangents.data(),
							   (vertex_count * 4) * sizeof(float));
					}

					for (unsigned int i = 0; i < vertex_count; ++i) {
						arrays.normals.push_back(normals[i]);
						arrays.uvs.push_back(uvs[i]);
						arrays.positions.push_back(positions[i] + pos);
						if (has_light_data) {
							const uint8_t self_light = get_light_at(voxel_index);
							float sun = VoxelLight::to_float(VoxelLight::get_sun(self_light));
							float block = VoxelLight::to_float(VoxelLight::get_block(self_light));
							if (voxel.light_emission > 0) {
								block = math::max(block, VoxelLight::to_float(voxel.light_emission));
							}
							arrays.colors.push_back(Color(sun, block, 1.0f, 1.0f) * modulate_color);
						} else {
							arrays.colors.push_back(modulate_color);
						}
					}

					const StdVector<int> &indices = surface.indices;
					const unsigned int index_count = indices.size();

					for (unsigned int i = 0; i < index_count; ++i) {
						arrays.indices.push_back(index_offset + indices[i]);
					}

					if (collision_surface != nullptr && surface.collision_enabled) {
						StdVector<Vector3f> &dst_positions = collision_surface->positions;
						StdVector<int> &dst_indices = collision_surface->indices;

						for (unsigned int i = 0; i < vertex_count; ++i) {
							dst_positions.push_back(positions[i] + pos);
						}
						for (unsigned int i = 0; i < index_count; ++i) {
							dst_indices.push_back(collision_surface_index_offset + indices[i]);
						}

						collision_surface_index_offset += vertex_count;
					}

					append_uv2_for_vertices(arrays, pre_inside_vertices, vertex_count, voxel.texture_layer);
					if (has_colored_light_data) {
						const uint16_t self_rgb = get_light_color_at(voxel_index);
						uint8_t lr = VoxelLightColor::get_r(self_rgb);
						uint8_t lg = VoxelLightColor::get_g(self_rgb);
						uint8_t lb = VoxelLightColor::get_b(self_rgb);
						if (voxel.light_emission > 0) {
							lr = math::max(lr, VoxelLightColor::get_r(voxel.light_emission_rgb));
							lg = math::max(lg, VoxelLightColor::get_g(voxel.light_emission_rgb));
							lb = math::max(lb, VoxelLightColor::get_b(voxel.light_emission_rgb));
						}
						append_custom0_uniform_for_vertices(
								arrays, pre_inside_vertices, vertex_count, lr * 17, lg * 17, lb * 17
						);
					}
					index_offset += vertex_count;
				}

				// Pipe / connected meshing: emit arms toward neighbors of same pipe_group or acceptors
				if (voxel.pipe_group_hash != 0 && model_surface_count > 0) {
					const BakedModel::Surface &pipe_surface = model_surfaces[0];
					VoxelMesherBlocky::Arrays &pipe_arrays = out_arrays_per_material[pipe_surface.material_id];
					int &pipe_index_offset = index_offsets[pipe_surface.material_id];
					const Vector3f ppos(x - 1, y - 1, z - 1);

					Color arm_color = modulate_color;
					uint8_t arm_r = 0, arm_g = 0, arm_b = 0;
					if (has_light_data) {
						const uint8_t self_light = get_light_at(voxel_index);
						float sun = VoxelLight::to_float(VoxelLight::get_sun(self_light));
						float block = VoxelLight::to_float(VoxelLight::get_block(self_light));
						if (voxel.light_emission > 0) {
							block = math::max(block, VoxelLight::to_float(voxel.light_emission));
						}
						arm_color = Color(sun, block, 1.0f, 1.0f) * modulate_color;
						if (has_colored_light_data) {
							const uint16_t self_rgb = get_light_color_at(voxel_index);
							arm_r = VoxelLightColor::get_r(self_rgb);
							arm_g = VoxelLightColor::get_g(self_rgb);
							arm_b = VoxelLightColor::get_b(self_rgb);
							if (voxel.light_emission > 0) {
								arm_r = math::max(arm_r, VoxelLightColor::get_r(voxel.light_emission_rgb));
								arm_g = math::max(arm_g, VoxelLightColor::get_g(voxel.light_emission_rgb));
								arm_b = math::max(arm_b, VoxelLightColor::get_b(voxel.light_emission_rgb));
							}
							arm_r *= 17;
							arm_g *= 17;
							arm_b *= 17;
						}
					}

					for (unsigned int side = 0; side < Cube::SIDE_COUNT; ++side) {
						const int neighbor_idx = voxel_index + side_neighbor_lut[side];
						const uint32_t neighbor_voxel_id = type_buffer[neighbor_idx];
						if (neighbor_voxel_id == AIR_ID || !library.has_model(neighbor_voxel_id)) {
							continue;
						}
						const BakedModel &other_vt = library.get_model(neighbor_voxel_id, get_variant_at(neighbor_idx));
						if (other_vt.pipe_group_hash == voxel.pipe_group_hash ||
							other_vt.pipe_acceptor_hash == voxel.pipe_group_hash) {
							emit_pipe_arm(
									pipe_arrays,
									pipe_index_offset,
									collision_surface,
									collision_surface_index_offset,
									ppos,
									side,
									voxel.pipe_radius,
									arm_color,
									voxel.texture_layer,
									pipe_surface.collision_enabled,
									!pipe_surface.tangents.empty(),
									has_colored_light_data,
									arm_r,
									arm_g,
									arm_b
							);
						}
					}
				}
			}
		}
	}
}

bool is_empty(const StdVector<VoxelMesherBlocky::Arrays> &arrays_per_material) {
	for (const VoxelMesherBlocky::Arrays &arrays : arrays_per_material) {
		if (arrays.indices.size() > 0) {
			return false;
		}
	}
	return true;
}

} // namespace blocky

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

VoxelMesherBlocky::VoxelMesherBlocky() {
	set_padding(PADDING, PADDING);
}

VoxelMesherBlocky::~VoxelMesherBlocky() {}

VoxelMesherBlocky::Cache &VoxelMesherBlocky::get_tls_cache() {
	thread_local Cache cache;
	return cache;
}

void VoxelMesherBlocky::set_library(Ref<VoxelBlockyLibraryBase> library) {
	RWLockWrite wlock(_parameters_lock);
	_parameters.library = library;
}

Ref<VoxelBlockyLibraryBase> VoxelMesherBlocky::get_library() const {
	RWLockRead rlock(_parameters_lock);
	return _parameters.library;
}

void VoxelMesherBlocky::set_occlusion_darkness(float darkness) {
	RWLockWrite wlock(_parameters_lock);
	_parameters.baked_occlusion_darkness = math::clamp(darkness, 0.0f, 1.0f);
}

float VoxelMesherBlocky::get_occlusion_darkness() const {
	RWLockRead rlock(_parameters_lock);
	return _parameters.baked_occlusion_darkness;
}

void VoxelMesherBlocky::set_occlusion_enabled(bool enable) {
	RWLockWrite wlock(_parameters_lock);
	_parameters.bake_occlusion = enable;
}

bool VoxelMesherBlocky::get_occlusion_enabled() const {
	RWLockRead rlock(_parameters_lock);
	return _parameters.bake_occlusion;
}

void VoxelMesherBlocky::set_light_enabled(bool enable) {
	RWLockWrite wlock(_parameters_lock);
	_parameters.bake_light = enable;
}

bool VoxelMesherBlocky::get_light_enabled() const {
	RWLockRead rlock(_parameters_lock);
	return _parameters.bake_light;
}

void VoxelMesherBlocky::set_shadow_occluder_side(Side side, bool enabled) {
	RWLockWrite wlock(_parameters_lock);
	if (enabled) {
		_parameters.shadow_occluders_mask |= (1 << side);
	} else {
		_parameters.shadow_occluders_mask &= ~(1 << side);
	}
}

bool VoxelMesherBlocky::get_shadow_occluder_side(Side side) const {
	RWLockRead rlock(_parameters_lock);
	return (_parameters.shadow_occluders_mask & (1 << side)) != 0;
}

uint8_t VoxelMesherBlocky::get_shadow_occluder_mask() const {
	RWLockRead rlock(_parameters_lock);
	return _parameters.shadow_occluders_mask;
}

VoxelMesherBlocky::TintMode VoxelMesherBlocky::get_tint_mode() const {
	RWLockRead rlock(_parameters_lock);
	return _parameters.tint_mode;
}

void VoxelMesherBlocky::set_tint_mode(const VoxelMesherBlocky::TintMode new_mode) {
	ZN_ASSERT_RETURN(new_mode >= 0 && new_mode < TINT_MODE_COUNT);
	RWLockWrite wlock(_parameters_lock);
	_parameters.tint_mode = new_mode;
}

void VoxelMesherBlocky::build(VoxelMesher::Output &output, const VoxelMesher::Input &input) {
	const VoxelBuffer::ChannelId channel = VoxelBuffer::CHANNEL_TYPE;
	Parameters params;
	{
		RWLockRead rlock(_parameters_lock);
		params = _parameters;
	}

	if (params.library.is_null()) {
		// This may be a configuration warning, the mesh will be left empty.
		// If it was an error it would spam unnecessarily in the editor as users set things up.
		return;
	}
	// ERR_FAIL_COND(params.library.is_null());

	Cache &cache = get_tls_cache();

	StdVector<Arrays> &arrays_per_material = cache.arrays_per_material;
	for (unsigned int i = 0; i < arrays_per_material.size(); ++i) {
		Arrays &a = arrays_per_material[i];
		a.clear();
	}

	float baked_occlusion_darkness = 0;
	if (params.bake_occlusion) {
		baked_occlusion_darkness = params.baked_occlusion_darkness / 3.0f;
	}

	// The technique is Culled faces.
	// Could be improved with greedy meshing: https://0fps.net/2012/06/30/meshing-in-a-minecraft-game/
	// However I don't feel it's worth it yet:
	// - Not so much gain for organic worlds with lots of texture variations
	// - Works well with cubes but not with any shape
	// - Slower
	// => Could be implemented in a separate class?

	const VoxelBuffer &voxels = input.voxels;

	// Iterate 3D padded data to extract voxel faces.
	// This is the most intensive job in this class, so all required data should be as fit as possible.

	// The buffer we receive MUST be dense (i.e not compressed, and channels allocated).
	// That means we can use raw pointers to voxel data inside instead of using the higher-level getters,
	// and then save a lot of time.

	if (voxels.get_channel_compression(channel) == VoxelBuffer::COMPRESSION_UNIFORM) {
		// All voxels have the same type.
		// If it's all air, nothing to do. If it's all cubes, nothing to do either.
		// TODO Handle edge case of uniform block with non-cubic voxels!
		// If the type of voxel still produces geometry in this situation (which is an absurd use case but not an
		// error), decompress into a backing array to still allow the use of the same algorithm.
		return;

	} else if (voxels.get_channel_compression(channel) != VoxelBuffer::COMPRESSION_NONE) {
		// No other form of compression is allowed
		ERR_PRINT("VoxelMesherBlocky received unsupported voxel compression");
		return;
	}

	Span<const uint8_t> raw_channel;
	if (!voxels.get_channel_as_bytes_read_only(channel, raw_channel)) {
		// Case supposedly handled before...
		ERR_PRINT("Something wrong happened");
		return;
	}

	const Vector3i block_size = voxels.get_size();
	const VoxelBuffer::Depth channel_depth = voxels.get_channel_depth(channel);
	const bool uses_palette = voxels.has_block_palette();

	VoxelMesher::Output::CollisionSurface *collision_surface = nullptr;
	if (input.collision_hint) {
		collision_surface = &output.collision_surface;
	}

	unsigned int material_count = 0;
	{
		// We can only access baked data. Only this data is made for multithreaded access.
		RWLockRead lock(params.library->get_baked_data_rw_lock());
		const blocky::BakedLibrary &library_baked_data = params.library->get_baked_data();

		material_count = library_baked_data.indexed_materials_count;

		if (arrays_per_material.size() < material_count) {
			arrays_per_material.resize(material_count);
		}

		const blocky::TintSampler tint_sampler =
				blocky::TintSampler::create(voxels, static_cast<blocky::TintSampler::Mode>(params.tint_mode));

		Span<const uint8_t> variant_channel;
		if (voxels.get_channel_depth(VoxelBuffer::CHANNEL_VARIANT) == VoxelBuffer::DEPTH_8_BIT) {
			voxels.get_channel_as_bytes_read_only(VoxelBuffer::CHANNEL_VARIANT, variant_channel);
		}
		const uint8_t uniform_variant = static_cast<uint8_t>(voxels.get_voxel(0, 0, 0, VoxelBuffer::CHANNEL_VARIANT));

		Span<const uint8_t> light_channel;
		const bool has_light_channel = voxels.get_channel_as_bytes_read_only(VoxelBuffer::CHANNEL_LIGHT, light_channel);
		const uint8_t uniform_light = static_cast<uint8_t>(voxels.get_voxel(0, 0, 0, VoxelBuffer::CHANNEL_LIGHT));
		const bool has_light_data = params.bake_light;

		Span<const uint16_t> light_color_channel;
		if (has_light_data && library_baked_data.has_colored_emitters &&
			voxels.get_channel_depth(VoxelBuffer::CHANNEL_LIGHT_COLOR) == VoxelBuffer::DEPTH_16_BIT &&
			voxels.get_channel_compression(VoxelBuffer::CHANNEL_LIGHT_COLOR) != VoxelBuffer::COMPRESSION_UNIFORM) {
			voxels.get_channel_data_read_only(VoxelBuffer::CHANNEL_LIGHT_COLOR, light_color_channel);
		}
		const uint16_t uniform_light_color =
				(has_light_data && library_baked_data.has_colored_emitters &&
				 voxels.get_channel_depth(VoxelBuffer::CHANNEL_LIGHT_COLOR) == VoxelBuffer::DEPTH_16_BIT)
				? static_cast<uint16_t>(voxels.get_voxel(0, 0, 0, VoxelBuffer::CHANNEL_LIGHT_COLOR))
				: 0;
		const bool has_colored_light_data = has_light_data && library_baked_data.has_colored_emitters &&
				(light_color_channel.size() > 0 || uniform_light_color != 0);

		if (uses_palette) {
			const StdVector<VoxelBuffer::PaletteEntry> &pal = voxels.get_block_palette();
			cache.palette_lut.resize(pal.size());
			cache.palette_lut[0] = blocky::AIR_ID;
			for (size_t i = 1; i < pal.size(); ++i) {
				const VoxelBuffer::PaletteEntry &entry = pal[i];
				if (entry.name.empty()) {
					cache.palette_lut[i] = entry.legacy_id;
				} else {
					auto it = library_baked_data.model_index_by_name.find(entry.name);
					cache.palette_lut[i] = (it != library_baked_data.model_index_by_name.end()) ? it->second : blocky::AIR_ID;
				}
			}

			const size_t lut_size = cache.palette_lut.size();
			if (channel_depth == VoxelBuffer::DEPTH_8_BIT) {
				const size_t volume = raw_channel.size();
				cache.remapped_type_ids.resize(volume);
				for (size_t i = 0; i < volume; ++i) {
					const uint8_t lid = raw_channel[i];
					cache.remapped_type_ids[i] = (lid < lut_size) ? cache.palette_lut[lid] : blocky::AIR_ID;
				}
			} else if (channel_depth == VoxelBuffer::DEPTH_16_BIT) {
				Span<const uint16_t> model_ids = raw_channel.reinterpret_cast_to<const uint16_t>();
				const size_t volume = model_ids.size();
				cache.remapped_type_ids.resize(volume);
				for (size_t i = 0; i < volume; ++i) {
					const uint16_t lid = model_ids[i];
					cache.remapped_type_ids[i] = (lid < lut_size) ? cache.palette_lut[lid] : blocky::AIR_ID;
				}
			} else {
				ERR_PRINT("Unsupported voxel depth for block palette");
				return;
			}

			Span<const uint32_t> resolved_ids = to_span_const(cache.remapped_type_ids);
			blocky::generate_mesh(
					arrays_per_material,
					collision_surface,
					resolved_ids,
					variant_channel,
					uniform_variant,
					light_channel,
					uniform_light,
					has_light_data,
					light_color_channel,
					uniform_light_color,
					has_colored_light_data,
					block_size,
					library_baked_data,
					params.bake_occlusion,
					baked_occlusion_darkness,
					tint_sampler
			);
			if (input.lod_index > 0) {
				blocky::append_skirts(
						resolved_ids, block_size, arrays_per_material, library_baked_data, tint_sampler
				);
			}
		} else {
			switch (channel_depth) {
				case VoxelBuffer::DEPTH_8_BIT:
					blocky::generate_mesh(
							arrays_per_material,
							collision_surface,
							raw_channel,
							variant_channel,
							uniform_variant,
							light_channel,
							uniform_light,
							has_light_data,
							light_color_channel,
							uniform_light_color,
							has_colored_light_data,
							block_size,
							library_baked_data,
							params.bake_occlusion,
							baked_occlusion_darkness,
							tint_sampler
					);
					if (input.lod_index > 0) {
						blocky::append_skirts(
								raw_channel, block_size, arrays_per_material, library_baked_data, tint_sampler
						);
					}
					break;

				case VoxelBuffer::DEPTH_16_BIT: {
					Span<const uint16_t> model_ids = raw_channel.reinterpret_cast_to<const uint16_t>();
					blocky::generate_mesh(
							arrays_per_material,
							collision_surface,
							model_ids,
							variant_channel,
							uniform_variant,
							light_channel,
							uniform_light,
							has_light_data,
							light_color_channel,
							uniform_light_color,
							has_colored_light_data,
							block_size,
							library_baked_data,
							params.bake_occlusion,
							baked_occlusion_darkness,
							tint_sampler
					);
					if (input.lod_index > 0) {
						blocky::append_skirts(model_ids, block_size, arrays_per_material, library_baked_data, tint_sampler);
					}
				} break;

				default:
					ERR_PRINT("Unsupported voxel depth");
					return;
			}
		}
	}

	if (input.lod_index > 0) {
		// Might not look good, but at least it's something
		const float lod_scale = 1 << input.lod_index;
		for (Arrays &arrays : arrays_per_material) {
			for (Vector3f &p : arrays.positions) {
				p = p * lod_scale;
			}
		}
		if (collision_surface != nullptr) {
			for (Vector3f &p : collision_surface->positions) {
				p = p * lod_scale;
			}
		}
	}

	// TODO Optimization: we could return a single byte array and use Mesh::add_surface down the line?
	// That API does not seem to exist yet though.

	bool has_any_custom0 = false;
	for (unsigned int i = 0; i < material_count; ++i) {
		if (!arrays_per_material[i].custom0.empty()) {
			has_any_custom0 = true;
			break;
		}
	}
	if (has_any_custom0) {
		output.mesh_flags |= (RenderingServerEnums::ARRAY_CUSTOM_RGBA8_UNORM << Mesh::ARRAY_FORMAT_CUSTOM0_SHIFT);
	}

	for (unsigned int material_index = 0; material_index < material_count; ++material_index) {
		Arrays &arrays = arrays_per_material[material_index];

		if (arrays.positions.size() != 0) {
			Array mesh_arrays;
			mesh_arrays.resize(Mesh::ARRAY_MAX);

			{
				PackedVector3Array positions;
				PackedVector2Array uvs;
				PackedVector3Array normals;
				PackedColorArray colors;
				PackedInt32Array indices;

				copy_to(positions, to_span_const(arrays.positions));
				copy_to(uvs, to_span_const(arrays.uvs));
				copy_to(normals, to_span_const(arrays.normals));
				copy_to(colors, to_span_const(arrays.colors));
				copy_to(indices, to_span_const(arrays.indices));

				mesh_arrays[Mesh::ARRAY_VERTEX] = positions;
				mesh_arrays[Mesh::ARRAY_TEX_UV] = uvs;
				mesh_arrays[Mesh::ARRAY_NORMAL] = normals;
				mesh_arrays[Mesh::ARRAY_COLOR] = colors;
				mesh_arrays[Mesh::ARRAY_INDEX] = indices;

				if (!arrays.uv2s.empty() && arrays.uv2s.size() == arrays.positions.size()) {
					PackedVector2Array uv2s;
					copy_to(uv2s, to_span_const(arrays.uv2s));
					mesh_arrays[Mesh::ARRAY_TEX_UV2] = uv2s;
				}

				if (arrays.tangents.size() > 0 && arrays.tangents.size() == arrays.positions.size() * 4) {
					PackedFloat32Array tangents;
					copy_to(tangents, to_span_const(arrays.tangents));
					mesh_arrays[Mesh::ARRAY_TANGENT] = tangents;
				}

				if (has_any_custom0) {
					const size_t expected_bytes = arrays.positions.size() * 4;
					if (arrays.custom0.size() < expected_bytes) {
						const size_t old_size = arrays.custom0.size();
						arrays.custom0.resize(expected_bytes, 0);
						for (size_t k = old_size + 3; k < expected_bytes; k += 4) {
							arrays.custom0[k] = 255;
						}
					}
					PackedByteArray custom0_bytes;
					copy_to(custom0_bytes, to_span_const(arrays.custom0));
					mesh_arrays[Mesh::ARRAY_CUSTOM0] = custom0_bytes;
				}
			}

			output.surfaces.push_back(Output::Surface());
			Output::Surface &surface = output.surfaces.back();
			surface.arrays = mesh_arrays;
			surface.material_index = material_index;
		}
		//  else {
		// 	// Empty
		// 	output.surfaces.push_back(Output::Surface());
		// }
	}

	if (params.shadow_occluders_mask != 0 && !blocky::is_empty(arrays_per_material)) {
		// TODO Candidate for temp allocator (maybe even stack allocator in this case?)
		blocky::OccluderArrays occluder_arrays;

		RWLockRead lock(params.library->get_baked_data_rw_lock());
		const blocky::BakedLibrary &library_baked_data = params.library->get_baked_data();

		const Span<const uint8_t> occ_raw = uses_palette
				? Span<const uint8_t>(
						  reinterpret_cast<const uint8_t *>(cache.remapped_type_ids.data()),
						  0,
						  cache.remapped_type_ids.size() * sizeof(uint32_t)
				  )
				: raw_channel;
		const VoxelBuffer::Depth occ_depth = uses_palette ? VoxelBuffer::DEPTH_32_BIT : channel_depth;

		blocky::generate_shadow_occluders(
				occluder_arrays,
				occ_raw,
				occ_depth,
				block_size,
				library_baked_data,
				params.shadow_occluders_mask
		);

		if (input.lod_index > 0) {
			const float lod_scale = 1 << input.lod_index;
			for (Vector3f &p : occluder_arrays.vertices) {
				p *= lod_scale;
			}
		}

		if (occluder_arrays.indices.size() > 0) {
			Array mesh_arrays;
			mesh_arrays.resize(Mesh::ARRAY_MAX);

			{
				PackedVector3Array vertices;
				PackedInt32Array indices;

				copy_to(vertices, to_span_const(occluder_arrays.vertices));
				copy_to(indices, to_span_const(occluder_arrays.indices));

				mesh_arrays[Mesh::ARRAY_VERTEX] = vertices;
				mesh_arrays[Mesh::ARRAY_INDEX] = indices;
			}

			output.shadow_occluder = mesh_arrays;
			// output.surfaces.push_back(Output::Surface());
			// Output::Surface &surface = output.surfaces.back();
			// surface.arrays = mesh_arrays;
			// surface.material_index = 0;
		}
	}

	output.primitive_type = Mesh::PRIMITIVE_TRIANGLES;
}

// Ref<Resource> VoxelMesherBlocky::duplicate(bool p_subresources) const {
// 	Parameters params;
// 	{
// 		RWLockRead rlock(_parameters_lock);
// 		params = _parameters;
// 	}

// 	if (p_subresources && params.library.is_valid()) {
// 		params.library = params.library->duplicate(true);
// 	}

// 	Ref<VoxelMesherBlocky> c;
// 	c.instantiate();
// 	c->_parameters = params;
// 	return c;
// }

int VoxelMesherBlocky::get_used_channels_mask() const {
	int mask = (1 << VoxelBuffer::CHANNEL_TYPE) | (1 << VoxelBuffer::CHANNEL_VARIANT);
	if (get_light_enabled()) {
		mask |= (1 << VoxelBuffer::CHANNEL_LIGHT) | (1 << VoxelBuffer::CHANNEL_LIGHT_COLOR);
	}
	switch (get_tint_mode()) {
		case TINT_NONE:
			break;
		case TINT_RAW_COLOR:
			mask |= (1 << VoxelBuffer::CHANNEL_COLOR);
			break;
		default:
			ZN_PRINT_ERROR_ONCE("Unknown tint mode");
			break;
	}
	return mask;
}

Ref<Material> VoxelMesherBlocky::get_material_by_index(unsigned int index) const {
	Ref<VoxelBlockyLibraryBase> lib = get_library();
	if (lib.is_null()) {
		return Ref<Material>();
	}
	return lib->get_material_by_index(index);
}

unsigned int VoxelMesherBlocky::get_material_index_count() const {
	Ref<VoxelBlockyLibraryBase> lib = get_library();
	if (lib.is_null()) {
		return 0;
	}
	return lib->get_material_index_count();
}

#ifdef TOOLS_ENABLED

void VoxelMesherBlocky::get_configuration_warnings(PackedStringArray &out_warnings) const {
	Ref<VoxelBlockyLibraryBase> library = get_library();

	if (library.is_null()) {
		out_warnings.append(String(ZN_TTR("{0} has no {1} assigned."))
									.format(
											varray(VoxelMesherBlocky::get_class_static(),
												   VoxelBlockyLibraryBase::get_class_static())
									));
		return;
	}

	const blocky::BakedLibrary &baked_data = library->get_baked_data();
	RWLockRead rlock(library->get_baked_data_rw_lock());

	if (baked_data.models.size() == 0) {
		out_warnings.append(String(ZN_TTR("The {0} assigned to {1} has no baked models."))
									.format(varray(library->get_class(), VoxelMesherBlocky::get_class_static())));
		return;
	}

	library->get_configuration_warnings(out_warnings);
}

#endif // TOOLS_ENABLED

void VoxelMesherBlocky::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_library", "voxel_library"), &VoxelMesherBlocky::set_library);
	ClassDB::bind_method(D_METHOD("get_library"), &VoxelMesherBlocky::get_library);

	ClassDB::bind_method(D_METHOD("set_occlusion_enabled", "enable"), &VoxelMesherBlocky::set_occlusion_enabled);
	ClassDB::bind_method(D_METHOD("get_occlusion_enabled"), &VoxelMesherBlocky::get_occlusion_enabled);

	ClassDB::bind_method(D_METHOD("set_light_enabled", "enable"), &VoxelMesherBlocky::set_light_enabled);
	ClassDB::bind_method(D_METHOD("get_light_enabled"), &VoxelMesherBlocky::get_light_enabled);

	ClassDB::bind_method(D_METHOD("set_occlusion_darkness", "value"), &VoxelMesherBlocky::set_occlusion_darkness);
	ClassDB::bind_method(D_METHOD("get_occlusion_darkness"), &VoxelMesherBlocky::get_occlusion_darkness);

	ClassDB::bind_method(
			D_METHOD("set_shadow_occluder_side", "side", "enabled"), &VoxelMesherBlocky::set_shadow_occluder_side
	);
	ClassDB::bind_method(D_METHOD("get_shadow_occluder_side", "side"), &VoxelMesherBlocky::get_shadow_occluder_side);

	ClassDB::bind_method(D_METHOD("set_tint_mode", "mode"), &VoxelMesherBlocky::set_tint_mode);
	ClassDB::bind_method(D_METHOD("get_tint_mode"), &VoxelMesherBlocky::get_tint_mode);

	ADD_PROPERTY(
			PropertyInfo(
					Variant::OBJECT,
					"library",
					PROPERTY_HINT_RESOURCE_TYPE,
					VoxelBlockyLibraryBase::get_class_static(),
					PROPERTY_USAGE_DEFAULT
					// Sadly we can't use this hint because the property type is abstract... can't just choose a
					// default child class. This hint becomes less and less useful everytime I come across it...
					//| PROPERTY_USAGE_EDITOR_INSTANTIATE_OBJECT
			),
			"set_library",
			"get_library"
	);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "occlusion_enabled"), "set_occlusion_enabled", "get_occlusion_enabled");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "light_enabled"), "set_light_enabled", "get_light_enabled");
	ADD_PROPERTY(
			PropertyInfo(Variant::FLOAT, "occlusion_darkness", PROPERTY_HINT_RANGE, "0,1,0.01"),
			"set_occlusion_darkness",
			"get_occlusion_darkness"
	);

	ADD_PROPERTY(
			PropertyInfo(Variant::INT, "tint_mode", PROPERTY_HINT_ENUM, "None,RawColor"),
			"set_tint_mode",
			"get_tint_mode"
	);

	ADD_GROUP("Shadow Occluders", "shadow_occluder_");

#define ADD_SHADOW_OCCLUDER_PROPERTY(m_name, m_flag)                                                                   \
	ADD_PROPERTYI(PropertyInfo(Variant::BOOL, m_name), "set_shadow_occluder_side", "get_shadow_occluder_side", m_flag);

	ADD_SHADOW_OCCLUDER_PROPERTY("shadow_occluder_negative_x", SIDE_NEGATIVE_X);
	ADD_SHADOW_OCCLUDER_PROPERTY("shadow_occluder_positive_x", SIDE_POSITIVE_X);
	ADD_SHADOW_OCCLUDER_PROPERTY("shadow_occluder_negative_y", SIDE_NEGATIVE_Y);
	ADD_SHADOW_OCCLUDER_PROPERTY("shadow_occluder_positive_y", SIDE_POSITIVE_Y);
	ADD_SHADOW_OCCLUDER_PROPERTY("shadow_occluder_negative_z", SIDE_NEGATIVE_Z);
	ADD_SHADOW_OCCLUDER_PROPERTY("shadow_occluder_positive_z", SIDE_POSITIVE_Z);

	BIND_ENUM_CONSTANT(SIDE_NEGATIVE_X);
	BIND_ENUM_CONSTANT(SIDE_POSITIVE_X);
	BIND_ENUM_CONSTANT(SIDE_NEGATIVE_Y);
	BIND_ENUM_CONSTANT(SIDE_POSITIVE_Y);
	BIND_ENUM_CONSTANT(SIDE_NEGATIVE_Z);
	BIND_ENUM_CONSTANT(SIDE_POSITIVE_Z);

	BIND_ENUM_CONSTANT(TINT_NONE);
	BIND_ENUM_CONSTANT(TINT_RAW_COLOR);
}

} // namespace zylann::voxel
