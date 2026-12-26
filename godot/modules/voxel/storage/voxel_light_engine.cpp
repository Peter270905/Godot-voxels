#include "voxel_light_engine.h"
#include "../util/math/funcs.h"

namespace zylann::voxel {

// Down neighbor is checked first so vertical daylight column reaches ground before lateral diffusion
static const Vector3i NEIGHBORS[6] = {
	Vector3i(0, -1, 0),
	Vector3i(1, 0, 0),
	Vector3i(-1, 0, 0),
	Vector3i(0, 0, 1),
	Vector3i(0, 0, -1),
	Vector3i(0, 1, 0)
};

void VoxelLightEngine::clear_queues() {
	_block_propagate_queue.clear();
	_block_remove_queue.clear();
	_color_propagate_queue.clear();
	_color_remove_queue.clear();
	_sun_propagate_queue.clear();
	_sun_remove_queue.clear();
}

// -------------------------------------------------------------------------------------------------
// Templated BFS propagation loops (inlined for VoxelBufferLightAccessor or generic accessors)
// -------------------------------------------------------------------------------------------------

template <typename TAccessor>
inline void propagate_block_light_template(
		TAccessor &accessor, FastQueue<VoxelLightEngine::LightNode> &queue, const VoxelLightEngine *engine) {
	const blocky::BakedLibrary *lib = accessor.get_library();

	while (!queue.empty()) {
		const VoxelLightEngine::LightNode node = queue.front();
		queue.pop();

		if (node.level <= 1) {
			continue;
		}

		for (int i = 0; i < 6; ++i) {
			const Vector3i npos = node.pos + NEIGHBORS[i];
			if (!accessor.is_valid_pos(npos)) {
				continue;
			}

			const uint16_t ntype = accessor.get_type_unchecked(npos);
			const uint8_t filter = engine->get_filter(lib, ntype);
			if (filter >= 15) {
				continue;
			}

			const uint8_t attenuation = (filter < 1) ? 1 : filter;
			if (node.level <= attenuation) {
				continue;
			}
			const uint8_t new_light = node.level - attenuation;

			const uint8_t cur_packed = accessor.get_light_unchecked(npos);
			const uint8_t cur_block_light = VoxelLight::get_block(cur_packed);

			if (new_light > cur_block_light) {
				accessor.set_light_unchecked(npos, VoxelLight::set_block(cur_packed, new_light));
				queue.push({ npos, new_light });
			}
		}
	}
}

template <typename TAccessor>
inline void propagate_block_light_color_template(
		TAccessor &accessor, FastQueue<VoxelLightEngine::ColorLightNode> &queue, const VoxelLightEngine *engine) {
	const blocky::BakedLibrary *lib = accessor.get_library();

	while (!queue.empty()) {
		const VoxelLightEngine::ColorLightNode node = queue.front();
		queue.pop();

		const uint8_t nr = VoxelLightColor::get_r(node.rgb);
		const uint8_t ng = VoxelLightColor::get_g(node.rgb);
		const uint8_t nb = VoxelLightColor::get_b(node.rgb);
		if (nr <= 1 && ng <= 1 && nb <= 1) {
			continue;
		}

		for (int i = 0; i < 6; ++i) {
			const Vector3i npos = node.pos + NEIGHBORS[i];
			if (!accessor.is_valid_pos(npos)) {
				continue;
			}

			const uint16_t ntype = accessor.get_type_unchecked(npos);
			const uint8_t filter = engine->get_filter(lib, ntype);
			if (filter >= 15) {
				continue;
			}

			const uint8_t attenuation = (filter < 1) ? 1 : filter;
			const uint8_t pr = (nr > attenuation) ? (nr - attenuation) : 0;
			const uint8_t pg = (ng > attenuation) ? (ng - attenuation) : 0;
			const uint8_t pb = (nb > attenuation) ? (nb - attenuation) : 0;
			if (pr == 0 && pg == 0 && pb == 0) {
				continue;
			}

			const uint16_t cur_rgb = accessor.get_light_color_unchecked(npos);
			const uint8_t cr = VoxelLightColor::get_r(cur_rgb);
			const uint8_t cg = VoxelLightColor::get_g(cur_rgb);
			const uint8_t cb = VoxelLightColor::get_b(cur_rgb);

			const uint8_t out_r = (pr > cr) ? pr : cr;
			const uint8_t out_g = (pg > cg) ? pg : cg;
			const uint8_t out_b = (pb > cb) ? pb : cb;

			if (out_r != cr || out_g != cg || out_b != cb) {
				const uint16_t packed = VoxelLightColor::pack(out_r, out_g, out_b);
				accessor.set_light_color_unchecked(npos, packed);
				queue.push({ npos, VoxelLightColor::pack(
						(pr > cr) ? pr : 0,
						(pg > cg) ? pg : 0,
						(pb > cb) ? pb : 0
				) });
			}
		}
	}
}

template <typename TAccessor>
inline void propagate_sun_light_template(
		TAccessor &accessor, FastQueue<VoxelLightEngine::LightNode> &queue, const VoxelLightEngine *engine) {
	const blocky::BakedLibrary *lib = accessor.get_library();

	while (!queue.empty()) {
		const VoxelLightEngine::LightNode node = queue.front();
		queue.pop();

		if (node.level <= 1) {
			continue;
		}

		for (int i = 0; i < 6; ++i) {
			const Vector3i npos = node.pos + NEIGHBORS[i];
			if (!accessor.is_valid_pos(npos)) {
				continue;
			}

			const uint16_t ntype = accessor.get_type_unchecked(npos);
			const uint8_t filter = engine->get_filter(lib, ntype);
			if (filter >= 15) {
				continue;
			}

			// Minecraft rule: direct sunlight ray of level 15 going downwards through transparent block (filter == 0) does not decay!
			uint8_t attenuation;
			if (filter == 0 && node.level == 15 && npos.y < node.pos.y) {
				attenuation = 0;
			} else {
				attenuation = (filter < 1) ? 1 : filter;
			}

			if (node.level <= attenuation) {
				continue;
			}
			const uint8_t new_light = node.level - attenuation;

			const uint8_t cur_packed = accessor.get_light_unchecked(npos);
			const uint8_t cur_sun_light = VoxelLight::get_sun(cur_packed);

			if (new_light > cur_sun_light) {
				accessor.set_light_unchecked(npos, VoxelLight::set_sun(cur_packed, new_light));
				queue.push({ npos, new_light });
			}
		}
	}
}

// -------------------------------------------------------------------------------------------------
// Block Light (Torches, Fire, Shrooms)
// -------------------------------------------------------------------------------------------------

void VoxelLightEngine::add_block_light(IVoxelLightAccessor &accessor, Vector3i pos, uint8_t emission) {
	if (emission == 0 || !accessor.is_valid_pos(pos)) {
		return;
	}
	const uint8_t cur_light = accessor.get_light(pos);
	accessor.set_light(pos, VoxelLight::set_block(cur_light, emission));
	_block_propagate_queue.push({ pos, emission });
	propagate_block_light(accessor);
}

void VoxelLightEngine::propagate_block_light(IVoxelLightAccessor &accessor) {
	propagate_block_light_template(accessor, _block_propagate_queue, this);
}

void VoxelLightEngine::remove_block_light(IVoxelLightAccessor &accessor, Vector3i pos, uint8_t old_level) {
	if (old_level == 0 || !accessor.is_valid_pos(pos)) {
		return;
	}

	_block_remove_queue.push({ pos, old_level });
	const uint8_t cur = accessor.get_light(pos);
	accessor.set_light(pos, VoxelLight::set_block(cur, 0));

	while (!_block_remove_queue.empty()) {
		const LightNode node = _block_remove_queue.front();
		_block_remove_queue.pop();

		for (int i = 0; i < 6; ++i) {
			const Vector3i npos = node.pos + NEIGHBORS[i];
			if (!accessor.is_valid_pos(npos)) {
				continue;
			}

			const uint8_t cur_packed = accessor.get_light(npos);
			const uint8_t neighbor_level = VoxelLight::get_block(cur_packed);

			if (neighbor_level != 0 && neighbor_level < node.level) {
				// Cascading light reduction
				accessor.set_light(npos, VoxelLight::set_block(cur_packed, 0));
				_block_remove_queue.push({ npos, neighbor_level });
			} else if (neighbor_level >= node.level) {
				// Re-propagate from neighboring light sources
				_block_propagate_queue.push({ npos, neighbor_level });
			}
		}
	}

	propagate_block_light(accessor);
}

// -------------------------------------------------------------------------------------------------
// Colored RGB Block Light (RGB444 in CHANNEL_LIGHT_COLOR)
// -------------------------------------------------------------------------------------------------

void VoxelLightEngine::add_block_light_color(IVoxelLightAccessor &accessor, Vector3i pos, uint16_t rgb) {
	if (rgb == 0 || !accessor.is_valid_pos(pos)) {
		return;
	}
	if (!accessor.ensure_light_color_storage()) {
		return;
	}
	const uint16_t cur_rgb = accessor.get_light_color(pos);
	const uint8_t out_r = math::max(VoxelLightColor::get_r(cur_rgb), VoxelLightColor::get_r(rgb));
	const uint8_t out_g = math::max(VoxelLightColor::get_g(cur_rgb), VoxelLightColor::get_g(rgb));
	const uint8_t out_b = math::max(VoxelLightColor::get_b(cur_rgb), VoxelLightColor::get_b(rgb));
	const uint16_t packed = VoxelLightColor::pack(out_r, out_g, out_b);
	accessor.set_light_color(pos, packed);
	_color_propagate_queue.push({ pos, rgb });
	propagate_block_light_color(accessor);
}

void VoxelLightEngine::propagate_block_light_color(IVoxelLightAccessor &accessor) {
	propagate_block_light_color_template(accessor, _color_propagate_queue, this);
}

void VoxelLightEngine::remove_block_light_color(IVoxelLightAccessor &accessor, Vector3i pos, uint16_t old_rgb) {
	if (old_rgb == 0 || !accessor.is_valid_pos(pos)) {
		return;
	}

	_color_remove_queue.push({ pos, old_rgb });
	accessor.set_light_color(pos, 0);

	while (!_color_remove_queue.empty()) {
		const ColorLightNode node = _color_remove_queue.front();
		_color_remove_queue.pop();

		const uint8_t nr = VoxelLightColor::get_r(node.rgb);
		const uint8_t ng = VoxelLightColor::get_g(node.rgb);
		const uint8_t nb = VoxelLightColor::get_b(node.rgb);

		for (int i = 0; i < 6; ++i) {
			const Vector3i npos = node.pos + NEIGHBORS[i];
			if (!accessor.is_valid_pos(npos)) {
				continue;
			}

			const uint16_t cur_rgb = accessor.get_light_color(npos);
			if (cur_rgb == 0) {
				continue;
			}
			const uint8_t cr = VoxelLightColor::get_r(cur_rgb);
			const uint8_t cg = VoxelLightColor::get_g(cur_rgb);
			const uint8_t cb = VoxelLightColor::get_b(cur_rgb);

			uint8_t rem_r = 0, rem_g = 0, rem_b = 0;
			uint8_t keep_r = cr, keep_g = cg, keep_b = cb;
			uint8_t prop_r = 0, prop_g = 0, prop_b = 0;

			if (cr != 0 && cr < nr) {
				rem_r = cr;
				keep_r = 0;
			} else if (cr >= nr && cr > 0) {
				prop_r = cr;
			}
			if (cg != 0 && cg < ng) {
				rem_g = cg;
				keep_g = 0;
			} else if (cg >= ng && cg > 0) {
				prop_g = cg;
			}
			if (cb != 0 && cb < nb) {
				rem_b = cb;
				keep_b = 0;
			} else if (cb >= nb && cb > 0) {
				prop_b = cb;
			}

			if (rem_r != 0 || rem_g != 0 || rem_b != 0) {
				accessor.set_light_color(npos, VoxelLightColor::pack(keep_r, keep_g, keep_b));
				_color_remove_queue.push({ npos, VoxelLightColor::pack(rem_r, rem_g, rem_b) });
			}
			if (prop_r != 0 || prop_g != 0 || prop_b != 0) {
				_color_propagate_queue.push({ npos, VoxelLightColor::pack(prop_r, prop_g, prop_b) });
			}
		}
	}

	propagate_block_light_color(accessor);
}

// -------------------------------------------------------------------------------------------------
// Sunlight (Sky & Day/Night Spread)
// -------------------------------------------------------------------------------------------------

void VoxelLightEngine::add_sun_light(IVoxelLightAccessor &accessor, Vector3i pos, uint8_t level) {
	if (level == 0 || !accessor.is_valid_pos(pos)) {
		return;
	}
	const uint8_t cur_light = accessor.get_light(pos);
	accessor.set_light(pos, VoxelLight::set_sun(cur_light, level));
	_sun_propagate_queue.push({ pos, level });
	propagate_sun_light(accessor);
}

void VoxelLightEngine::propagate_sun_light(IVoxelLightAccessor &accessor) {
	propagate_sun_light_template(accessor, _sun_propagate_queue, this);
}

void VoxelLightEngine::remove_sun_light(IVoxelLightAccessor &accessor, Vector3i pos, uint8_t old_level) {
	if (old_level == 0 || !accessor.is_valid_pos(pos)) {
		return;
	}

	_sun_remove_queue.push({ pos, old_level });
	const uint8_t cur = accessor.get_light(pos);
	accessor.set_light(pos, VoxelLight::set_sun(cur, 0));

	if (old_level == 15) {
		const blocky::BakedLibrary *lib = accessor.get_library();
		Vector3i down_pos = pos + Vector3i(0, -1, 0);
		while (accessor.is_valid_pos(down_pos)) {
			const uint8_t d_light = accessor.get_light(down_pos);
			const uint8_t d_sun = VoxelLight::get_sun(d_light);
			if (d_sun != 15) {
				break;
			}
			accessor.set_light(down_pos, VoxelLight::set_sun(d_light, 0));
			_sun_remove_queue.push({ down_pos, 15 });
			if (get_filter(lib, accessor.get_type(down_pos)) >= 15) {
				break;
			}
			down_pos.y -= 1;
		}
	}

	while (!_sun_remove_queue.empty()) {
		const LightNode node = _sun_remove_queue.front();
		_sun_remove_queue.pop();

		for (int i = 0; i < 6; ++i) {
			const Vector3i npos = node.pos + NEIGHBORS[i];
			if (!accessor.is_valid_pos(npos)) {
				continue;
			}

			const uint8_t cur_packed = accessor.get_light(npos);
			const uint8_t neighbor_level = VoxelLight::get_sun(cur_packed);

			if (neighbor_level != 0 && neighbor_level < node.level) {
				accessor.set_light(npos, VoxelLight::set_sun(cur_packed, 0));
				_sun_remove_queue.push({ npos, neighbor_level });
			} else if (neighbor_level >= node.level) {
				_sun_propagate_queue.push({ npos, neighbor_level });
			}
		}
	}

	propagate_sun_light(accessor);
}

// -------------------------------------------------------------------------------------------------
// High-level Block Placed / Removed Notifications
// -------------------------------------------------------------------------------------------------

void VoxelLightEngine::on_block_placed(IVoxelLightAccessor &accessor, Vector3i pos, uint16_t new_type, uint8_t new_variant) {
	if (!accessor.is_valid_pos(pos)) {
		return;
	}
	const blocky::BakedLibrary *lib = accessor.get_library();
	const uint8_t filter = get_filter(lib, new_type);
	const uint8_t emission = get_emission(lib, new_type, new_variant);
	const uint16_t emission_rgb = get_emission_rgb(lib, new_type, new_variant);
	const bool use_color = (lib != nullptr && lib->has_colored_emitters);

	const uint8_t old_packed = accessor.get_light(pos);
	const uint8_t old_block_light = VoxelLight::get_block(old_packed);
	const uint8_t old_sun_light = VoxelLight::get_sun(old_packed);

	if (filter > 0) {
		if (old_block_light > 0) {
			remove_block_light(accessor, pos, old_block_light);
		}
		if (old_sun_light > 0) {
			remove_sun_light(accessor, pos, old_sun_light);
		}
		if (use_color) {
			const uint16_t old_rgb = accessor.get_light_color(pos);
			if (old_rgb != 0) {
				remove_block_light_color(accessor, pos, old_rgb);
			}
		}
	}

	if (emission > 0) {
		add_block_light(accessor, pos, emission);
		if (use_color && emission_rgb != 0) {
			add_block_light_color(accessor, pos, emission_rgb);
		}
	}
}

void VoxelLightEngine::on_block_removed(IVoxelLightAccessor &accessor, Vector3i pos, uint16_t old_type, uint8_t old_variant) {
	if (!accessor.is_valid_pos(pos)) {
		return;
	}
	const blocky::BakedLibrary *lib = accessor.get_library();
	const uint8_t old_emission = get_emission(lib, old_type, old_variant);
	const uint16_t old_emission_rgb = get_emission_rgb(lib, old_type, old_variant);
	const bool use_color = (lib != nullptr && lib->has_colored_emitters);

	if (old_emission > 0) {
		remove_block_light(accessor, pos, old_emission);
		if (use_color && old_emission_rgb != 0) {
			remove_block_light_color(accessor, pos, old_emission_rgb);
		}
	}

	// Sunlight vertical ray check: if block above has sun=15, beam continues straight down
	const Vector3i up_pos = pos + Vector3i(0, 1, 0);
	if (accessor.is_valid_pos(up_pos)) {
		const uint8_t up_sun = VoxelLight::get_sun(accessor.get_light(up_pos));
		if (up_sun == 15) {
			Vector3i down_pos = pos;
			while (accessor.is_valid_pos(down_pos)) {
				const uint16_t d_type = accessor.get_type(down_pos);
				if (get_filter(lib, d_type) >= 15) {
					break;
				}
				const uint8_t light = accessor.get_light(down_pos);
				accessor.set_light(down_pos, VoxelLight::set_sun(light, 15));
				_sun_propagate_queue.push({ down_pos, 15 });
				down_pos.y -= 1;
			}
		}
	}

	// Re-propagate block light and sunlight from all 6 neighbors into the newly opened cell
	for (int i = 0; i < 6; ++i) {
		const Vector3i npos = pos + NEIGHBORS[i];
		if (!accessor.is_valid_pos(npos)) {
			continue;
		}
		const uint8_t n_packed = accessor.get_light(npos);
		const uint8_t n_block = VoxelLight::get_block(n_packed);
		const uint8_t n_sun = VoxelLight::get_sun(n_packed);
		if (n_block > 1) {
			_block_propagate_queue.push({ npos, n_block });
		}
		if (n_sun > 1) {
			_sun_propagate_queue.push({ npos, n_sun });
		}
		if (use_color) {
			const uint16_t n_rgb = accessor.get_light_color(npos);
			if (VoxelLightColor::max_component(n_rgb) > 1) {
				_color_propagate_queue.push({ npos, n_rgb });
			}
		}
	}

	propagate_block_light(accessor);
	propagate_sun_light(accessor);
	if (use_color && !_color_propagate_queue.empty()) {
		propagate_block_light_color(accessor);
	}
}

void VoxelLightEngine::on_variant_changed(
		IVoxelLightAccessor &accessor, Vector3i pos, uint16_t type, uint8_t old_variant, uint8_t new_variant) {
	if (!accessor.is_valid_pos(pos) || type == 0) {
		return;
	}
	const blocky::BakedLibrary *lib = accessor.get_library();
	const uint8_t old_emission = get_emission(lib, type, old_variant);
	const uint8_t new_emission = get_emission(lib, type, new_variant);
	const uint16_t old_rgb = get_emission_rgb(lib, type, old_variant);
	const uint16_t new_rgb = get_emission_rgb(lib, type, new_variant);
	const bool use_color = (lib != nullptr && lib->has_colored_emitters);
	if (old_emission == new_emission && (!use_color || old_rgb == new_rgb)) {
		return;
	}
	if (old_emission > 0) {
		remove_block_light(accessor, pos, old_emission);
		if (use_color && old_rgb != 0) {
			remove_block_light_color(accessor, pos, old_rgb);
		}
	}
	if (new_emission > 0) {
		add_block_light(accessor, pos, new_emission);
		if (use_color && new_rgb != 0) {
			add_block_light_color(accessor, pos, new_rgb);
		}
	}
}

// -------------------------------------------------------------------------------------------------
// Full Buffer / Chunk Lighting Calculation
// -------------------------------------------------------------------------------------------------

void VoxelLightEngine::calculate_buffer_lighting(
		VoxelBuffer &buffer, const blocky::BakedLibrary *library, bool calculate_sunlight) {
	if (buffer.is_uniform(VoxelBuffer::CHANNEL_TYPE)) {
		const uint16_t type = static_cast<uint16_t>(buffer.get_voxel(0, 0, 0, VoxelBuffer::CHANNEL_TYPE));
		const bool has_variants = (library != nullptr && library->has_model(type) && library->models[type].has_variants);
		if (!has_variants || buffer.is_uniform(VoxelBuffer::CHANNEL_VARIANT)) {
			const uint8_t variant = has_variants ? static_cast<uint8_t>(buffer.get_voxel(0, 0, 0, VoxelBuffer::CHANNEL_VARIANT)) : 0;
			const uint8_t emission = get_emission(library, type, variant);
			if (emission == 0) {
				if (type == 0 && calculate_sunlight) {
					buffer.fill(VoxelLight::set_sun(0, 15), VoxelBuffer::CHANNEL_LIGHT);
				} else {
					buffer.fill(0, VoxelBuffer::CHANNEL_LIGHT);
				}
				return;
			}
		}
	}

	VoxelBufferLightAccessor accessor(buffer, library);
	const Vector3i size = buffer.get_size();

	clear_queues();

	// 1. Fast flat scan for block light emitters
	const bool use_color = (library != nullptr && library->has_colored_emitters);
	const size_t volume = static_cast<size_t>(size.x * size.y * size.z);
	if (accessor.has_types_16()) {
		Span<const uint16_t> types = accessor.get_types_16();
		for (size_t i = 0; i < volume; ++i) {
			const uint16_t type = types[i];
			const uint8_t variant = (library != nullptr && library->has_model(type) && library->models[type].has_variants) ? accessor.get_variant_fast_index(i) : 0;
			const uint8_t emission = get_emission(library, type, variant);
			if (emission > 0) {
				const int y = static_cast<int>(i % size.y);
				const size_t xz = i / size.y;
				const int x = static_cast<int>(xz % size.x);
				const int z = static_cast<int>(xz / size.x);
				const uint8_t cur = accessor.get_light_fast_index(i);
				accessor.set_light_fast_index(i, VoxelLight::set_block(cur, emission));
				_block_propagate_queue.push({ Vector3i(x, y, z), emission });
				if (use_color) {
					const uint16_t rgb = get_emission_rgb(library, type, variant);
					if (rgb != 0 && accessor.ensure_light_color_storage()) {
						accessor.set_light_color_fast_index(i, rgb);
						_color_propagate_queue.push({ Vector3i(x, y, z), rgb });
					}
				}
			}
		}
	} else {
		for (int z = 0; z < size.z; ++z) {
			for (int x = 0; x < size.x; ++x) {
				for (int y = 0; y < size.y; ++y) {
					const uint16_t type = accessor.get_type_fast(x, y, z);
					const uint8_t variant = (library != nullptr && library->has_model(type) && library->models[type].has_variants) ? accessor.get_variant_fast(x, y, z) : 0;
					const uint8_t emission = get_emission(library, type, variant);
					if (emission > 0) {
						const uint8_t cur = accessor.get_light_fast(x, y, z);
						accessor.set_light_fast(x, y, z, VoxelLight::set_block(cur, emission));
						_block_propagate_queue.push({ Vector3i(x, y, z), emission });
						if (use_color) {
							const uint16_t rgb = get_emission_rgb(library, type, variant);
							if (rgb != 0 && accessor.ensure_light_color_storage()) {
								accessor.set_light_color_fast_index(accessor.get_flat_index(x, y, z), rgb);
								_color_propagate_queue.push({ Vector3i(x, y, z), rgb });
							}
						}
					}
				}
			}
		}
	}

	// 2. Scan sunlight columns (straight down from sky to first non-transparent block)
	if (calculate_sunlight) {
		StdVector<int16_t> bottom_y;
		bottom_y.resize(size.x * size.z, size.y);

		for (int z = 0; z < size.z; ++z) {
			for (int x = 0; x < size.x; ++x) {
				int last_y = size.y;
				for (int y = size.y - 1; y >= 0; --y) {
					const uint16_t type = accessor.get_type_fast(x, y, z);
					const uint8_t filter = get_filter(library, type);
					if (filter > 0) {
						// Blocked: anything not fully transparent stops primary beam (Phase 1.4)
						break;
					}
					const uint8_t cur = accessor.get_light_fast(x, y, z);
					accessor.set_light_fast(x, y, z, VoxelLight::set_sun(cur, 15));
					last_y = y;
				}
				bottom_y[x + z * size.x] = last_y;
			}
		}

		// Queue only boundary sky voxels that can propagate
		_sun_propagate_queue.reserve(1024);
		for (int z = 0; z < size.z; ++z) {
			for (int x = 0; x < size.x; ++x) {
				const int b_y = bottom_y[x + z * size.x];
				if (b_y >= size.y) {
					continue;
				}

				int max_neighbor_bottom = b_y;
				if (x > 0) {
					max_neighbor_bottom = math::max(max_neighbor_bottom, static_cast<int>(bottom_y[(x - 1) + z * size.x]));
				}
				if (x + 1 < size.x) {
					max_neighbor_bottom = math::max(max_neighbor_bottom, static_cast<int>(bottom_y[(x + 1) + z * size.x]));
				}
				if (z > 0) {
					max_neighbor_bottom = math::max(max_neighbor_bottom, static_cast<int>(bottom_y[x + (z - 1) * size.x]));
				}
				if (z + 1 < size.z) {
					max_neighbor_bottom = math::max(max_neighbor_bottom, static_cast<int>(bottom_y[x + (z + 1) * size.x]));
				}

				const int queue_end = math::min(static_cast<int>(size.y), max_neighbor_bottom + 1);
				for (int y = b_y; y < queue_end; ++y) {
					_sun_propagate_queue.push({ Vector3i(x, y, z), 15 });
				}
			}
		}
	}

	// 3. Propagate queues with inlined fast accessor
	propagate_sun_light_template(accessor, _sun_propagate_queue, this);
	propagate_block_light_template(accessor, _block_propagate_queue, this);
	if (use_color && !_color_propagate_queue.empty()) {
		propagate_block_light_color_template(accessor, _color_propagate_queue, this);
	}
}

void VoxelLightEngine::calculate_buffer_lighting_with_heightmap(
		VoxelBuffer &buffer,
		const blocky::BakedLibrary *library,
		Span<const int32_t> heightmap,
		int origin_y
) {
	if (buffer.is_uniform(VoxelBuffer::CHANNEL_TYPE)) {
		const uint16_t type = static_cast<uint16_t>(buffer.get_voxel(0, 0, 0, VoxelBuffer::CHANNEL_TYPE));
		const bool has_variants = (library != nullptr && library->has_model(type) && library->models[type].has_variants);
		if (!has_variants || buffer.is_uniform(VoxelBuffer::CHANNEL_VARIANT)) {
			const uint8_t variant = has_variants ? static_cast<uint8_t>(buffer.get_voxel(0, 0, 0, VoxelBuffer::CHANNEL_VARIANT)) : 0;
			const uint8_t emission = get_emission(library, type, variant);
			if (emission == 0 && type != 0) {
				buffer.fill(0, VoxelBuffer::CHANNEL_LIGHT);
				return;
			}
		}
	}

	VoxelBufferLightAccessor accessor(buffer, library);
	const Vector3i size = buffer.get_size();

	clear_queues();

	// 1. Fast flat scan for block light emitters
	const bool use_color = (library != nullptr && library->has_colored_emitters);
	const size_t volume = static_cast<size_t>(size.x * size.y * size.z);
	if (accessor.has_types_16()) {
		Span<const uint16_t> types = accessor.get_types_16();
		for (size_t i = 0; i < volume; ++i) {
			const uint16_t type = types[i];
			const uint8_t variant = (library != nullptr && library->has_model(type) && library->models[type].has_variants) ? accessor.get_variant_fast_index(i) : 0;
			const uint8_t emission = get_emission(library, type, variant);
			if (emission > 0) {
				const int y = static_cast<int>(i % size.y);
				const size_t xz = i / size.y;
				const int x = static_cast<int>(xz % size.x);
				const int z = static_cast<int>(xz / size.x);
				const uint8_t cur = accessor.get_light_fast_index(i);
				accessor.set_light_fast_index(i, VoxelLight::set_block(cur, emission));
				_block_propagate_queue.push({ Vector3i(x, y, z), emission });
				if (use_color) {
					const uint16_t rgb = get_emission_rgb(library, type, variant);
					if (rgb != 0 && accessor.ensure_light_color_storage()) {
						accessor.set_light_color_fast_index(i, rgb);
						_color_propagate_queue.push({ Vector3i(x, y, z), rgb });
					}
				}
			}
		}
	} else {
		for (int z = 0; z < size.z; ++z) {
			for (int x = 0; x < size.x; ++x) {
				for (int y = 0; y < size.y; ++y) {
					const uint16_t type = accessor.get_type_fast(x, y, z);
					const uint8_t variant = (library != nullptr && library->has_model(type) && library->models[type].has_variants) ? accessor.get_variant_fast(x, y, z) : 0;
					const uint8_t emission = get_emission(library, type, variant);
					if (emission > 0) {
						const uint8_t cur = accessor.get_light_fast(x, y, z);
						accessor.set_light_fast(x, y, z, VoxelLight::set_block(cur, emission));
						_block_propagate_queue.push({ Vector3i(x, y, z), emission });
						if (use_color) {
							const uint16_t rgb = get_emission_rgb(library, type, variant);
							if (rgb != 0 && accessor.ensure_light_color_storage()) {
								accessor.set_light_color_fast_index(accessor.get_flat_index(x, y, z), rgb);
								_color_propagate_queue.push({ Vector3i(x, y, z), rgb });
							}
						}
					}
				}
			}
		}
	}

	// 2. Scan sunlight columns based on heightmap
	const bool has_heightmap = heightmap.size() >= static_cast<size_t>(size.x * size.z);
	StdVector<int16_t> bottom_y;
	bottom_y.resize(size.x * size.z, size.y);

	for (int z = 0; z < size.z; ++z) {
		for (int x = 0; x < size.x; ++x) {
			int surface_local_y = size.y; // Default: all sky
			if (has_heightmap) {
				const int surface_world_y = heightmap[x + z * size.x];
				surface_local_y = surface_world_y - origin_y;
			}

			// If the surface is at or above the top of this buffer, this column is underground!
			if (surface_local_y >= size.y) {
				continue;
			}

			// From top down to first solid/filtering block: sunlight = 15.
			// Since surface_local_y < size.y, this column is open to sky from the top of the buffer,
			// so do not stop early at surface_local_y (otherwise carved pits/valleys stay unlit).
			int last_y = size.y;
			for (int y = size.y - 1; y >= 0; --y) {
				const uint16_t type = accessor.get_type_fast(x, y, z);
				const uint8_t filter = get_filter(library, type);
				if (filter > 0) {
					// Hit a non-fully-transparent block (e.g. tree leaf, roof, water) above the ground (Phase 1.4)
					break;
				}
				const uint8_t cur = accessor.get_light_fast(x, y, z);
				accessor.set_light_fast(x, y, z, VoxelLight::set_sun(cur, 15));
				last_y = y;
			}
			bottom_y[x + z * size.x] = last_y;
		}
	}

	// Queue only boundary sky voxels that can propagate
	_sun_propagate_queue.reserve(1024);
	for (int z = 0; z < size.z; ++z) {
		for (int x = 0; x < size.x; ++x) {
			const int b_y = bottom_y[x + z * size.x];
			if (b_y >= size.y) {
				continue;
			}

			int max_neighbor_bottom = b_y;
			if (x > 0) {
				max_neighbor_bottom = math::max(max_neighbor_bottom, static_cast<int>(bottom_y[(x - 1) + z * size.x]));
			}
			if (x + 1 < size.x) {
				max_neighbor_bottom = math::max(max_neighbor_bottom, static_cast<int>(bottom_y[(x + 1) + z * size.x]));
			}
			if (z > 0) {
				max_neighbor_bottom = math::max(max_neighbor_bottom, static_cast<int>(bottom_y[x + (z - 1) * size.x]));
			}
			if (z + 1 < size.z) {
				max_neighbor_bottom = math::max(max_neighbor_bottom, static_cast<int>(bottom_y[x + (z + 1) * size.x]));
			}

			const int queue_end = math::min(static_cast<int>(size.y), max_neighbor_bottom + 1);
			for (int y = b_y; y < queue_end; ++y) {
				_sun_propagate_queue.push({ Vector3i(x, y, z), 15 });
			}
		}
	}

	// 3. Propagate queues with inlined fast accessor
	propagate_sun_light_template(accessor, _sun_propagate_queue, this);
	propagate_block_light_template(accessor, _block_propagate_queue, this);
	if (use_color && !_color_propagate_queue.empty()) {
		propagate_block_light_color_template(accessor, _color_propagate_queue, this);
	}
}

} // namespace zylann::voxel
