#include "voxel_blocky_model.h"
#include "../../storage/voxel_light.h"
#include "../../util/containers/container_funcs.h"
#include "../../util/godot/classes/array_mesh.h"
#include "../../util/godot/classes/base_material_3d.h"
#include "../../util/godot/classes/shader_material.h"
#include "../../util/godot/core/array.h"
#include "../../util/godot/core/string.h"
#include "../../util/math/conv.h"
#include "../../util/math/vector3.h"
#include "../../util/string/format.h"
#include "blocky_material_indexer.h"
#include "blocky_model_baking_context.h"
#include "voxel_blocky_library.h"

#ifdef ZN_GODOT
#include "../../util/godot/core/class_db.h"
#endif

// TODO Only required because of MAX_MATERIALS... could be enough inverting that dependency
#include "voxel_mesher_blocky.h"

#include "voxel_blocky_model_cube.h"

namespace zylann::voxel {

VoxelBlockyModel::VoxelBlockyModel() : _color(1.f, 1.f, 1.f) {}

bool VoxelBlockyModel::_set(const StringName &p_name, const Variant &p_value) {
	String property_name = p_name;

	if (property_name.begins_with("material_override_")) {
		const int index = property_name.substr(string_literal_length("material_override_")).to_int();
		set_material_override(index, p_value);
		return true;

	} else if (property_name.begins_with("collision_enabled_")) {
		const int index = property_name.substr(string_literal_length("collision_enabled_")).to_int();
		set_mesh_collision_enabled(index, p_value);
		return true;
	}

	// LEGACY

	if (property_name.begins_with("cube_tiles_")) {
		String s = property_name.substr(string_literal_length("cube_tiles_"), property_name.length());
		Cube::Side side = VoxelBlockyModelCube::name_to_side(s);
		if (side != Cube::SIDE_COUNT) {
			Vector2 v = p_value;
			_legacy_properties.cube_tiles[side] = Vector2f(v.x, v.y);
			return true;
		}
		_legacy_properties.found = true;
		return true;

	} else if (property_name == "geometry_type") {
		_legacy_properties.geometry_type = LegacyProperties::GeometryType(int(p_value));
		_legacy_properties.found = true;
		return true;

	} else if (property_name == "voxel_name") {
		_legacy_properties.name = p_value;
		_legacy_properties.found = true;
		return true;

	} else if (property_name == "custom_mesh") {
		_legacy_properties.custom_mesh = p_value;
		_legacy_properties.found = true;
		return true;
	}

	return false;
}

bool VoxelBlockyModel::_get(const StringName &p_name, Variant &r_ret) const {
	String property_name = p_name;

	if (property_name.begins_with("material_override_")) {
		const int index = property_name.substr(string_literal_length("material_override_")).to_int();
		r_ret = get_material_override(index);
		return true;

	} else if (property_name.begins_with("collision_enabled_")) {
		const int index = property_name.substr(string_literal_length("collision_enabled_")).to_int();
		r_ret = is_mesh_collision_enabled(index);
		return true;
	}

	// LEGACY

	if (property_name.begins_with("cube_tiles_")) {
		String s = property_name.substr(string_literal_length("cube_tiles_"), property_name.length());
		Cube::Side side = VoxelBlockyModelCube::name_to_side(s);
		if (side != Cube::SIDE_COUNT) {
			const Vector2f f = _legacy_properties.cube_tiles[side];
			r_ret = Vector2(f.x, f.y);
			return true;
		}

	} else if (property_name == "geometry_type") {
		r_ret = int(_legacy_properties.geometry_type);
		return true;

	} else if (property_name == "voxel_name") {
		r_ret = _legacy_properties.name;
		return true;

	} else if (property_name == "custom_mesh") {
		r_ret = _legacy_properties.custom_mesh;
		return true;
	}

	return false;
}

void VoxelBlockyModel::_get_property_list(List<PropertyInfo> *p_list) const {
	if (_surface_count > 0) {
		p_list->push_back(PropertyInfo(
				Variant::NIL, "Material overrides", PROPERTY_HINT_NONE, "material_override_", PROPERTY_USAGE_GROUP
		));

		for (unsigned int i = 0; i < _surface_count; ++i) {
			p_list->push_back(PropertyInfo(
					Variant::OBJECT,
					String("material_override_{0}").format(varray(i)),
					PROPERTY_HINT_RESOURCE_TYPE,
					zylann::godot::MATERIAL_3D_PROPERTY_HINT_STRING
			));
		}

		p_list->push_back(PropertyInfo(
				Variant::NIL, "Mesh collision", PROPERTY_HINT_NONE, "collision_enabled_", PROPERTY_USAGE_GROUP
		));

		for (unsigned int i = 0; i < _surface_count; ++i) {
			p_list->push_back(PropertyInfo(Variant::BOOL, String("collision_enabled_{0}").format(varray(i))));
		}
	}
}

// void VoxelBlockyModel::set_voxel_name(String name) {
// 	_name = name;
// }

// void VoxelBlockyModel::set_id(int id) {
// 	ERR_FAIL_COND(id < 0 || (unsigned int)id >= VoxelBlockyLibrary::MAX_VOXEL_TYPES);
// 	// Cannot modify ID after creation
// 	ERR_FAIL_COND_MSG(_id != -1, "ID cannot be modified after being added to a library");
// 	_id = id;
// }

void VoxelBlockyModel::set_color(Color color) {
	if (color != _color) {
		_color = color;
		emit_changed();
	}
}

void VoxelBlockyModel::set_material_override(int index, Ref<Material> material) {
	// TODO Can't check for `_surface_count` instead, because there is no guarantee about the order in which Godot will
	// set properties when loading the resource. The mesh could be set later, so we can't know the number of surfaces.
	ERR_FAIL_INDEX(index, int(_surface_params.size()));
	_surface_params[index].material_override = material;
	emit_changed();
}

Ref<Material> VoxelBlockyModel::get_material_override(int index) const {
	// TODO Can't check for `_surface_count` instead, because there is no guarantee about the order in which Godot will
	// set properties when loading the resource. The mesh could be set later, so we can't know the number of surfaces.
	ERR_FAIL_INDEX_V(index, int(_surface_params.size()), Ref<Material>());
	return _surface_params[index].material_override;
}

bool VoxelBlockyModel::has_material_override() const {
	for (const SurfaceParams &sp : _surface_params) {
		if (sp.material_override.is_valid()) {
			return true;
		}
	}
	return false;
}

void VoxelBlockyModel::set_mesh_collision_enabled(int surface_index, bool enabled) {
	// TODO Can't check for `_surface_count` instead, because there is no guarantee about the order in which Godot will
	// set properties when loading the resource. The mesh could be set later, so we can't know the number of surfaces.
	ERR_FAIL_INDEX(surface_index, int(_surface_params.size()));
	_surface_params[surface_index].collision_enabled = enabled;
}

bool VoxelBlockyModel::is_mesh_collision_enabled(int surface_index) const {
	// TODO Can't check for `_surface_count` instead, because there is no guarantee about the order in which Godot will
	// set properties when loading the resource. The mesh could be set later, so we can't know the number of surfaces.
	ERR_FAIL_INDEX_V(surface_index, int(_surface_params.size()), false);
	return _surface_params[surface_index].collision_enabled;
}

void VoxelBlockyModel::set_transparency_index(int i) {
	_transparency_index = math::clamp(i, 0, 255);
}

void VoxelBlockyModel::set_culls_neighbors(bool cn) {
	_culls_neighbors = cn;
}

void VoxelBlockyModel::set_lod_skirts_enabled(bool enabled) {
	_lod_skirts = enabled;
}

bool VoxelBlockyModel::get_lod_skirts_enabled() const {
	return _lod_skirts;
}

void VoxelBlockyModel::set_light_emission(int emission) {
	_light_emission = math::clamp(emission, 0, 15);
}

int VoxelBlockyModel::get_light_emission() const {
	return _light_emission;
}

void VoxelBlockyModel::set_light_filter(int filter) {
	_light_filter = math::clamp(filter, 0, 15);
}

int VoxelBlockyModel::get_light_filter() const {
	return _light_filter;
}

void VoxelBlockyModel::set_light_emission_color(Color color) {
	_light_emission_color = Color(
			math::clamp(color.r, 0.0f, 1.0f),
			math::clamp(color.g, 0.0f, 1.0f),
			math::clamp(color.b, 0.0f, 1.0f),
			1.0f
	);
}

Color VoxelBlockyModel::get_light_emission_color() const {
	return _light_emission_color;
}

void VoxelBlockyModel::set_texture_layer(int layer) {
	_texture_layer = layer;
}

int VoxelBlockyModel::get_texture_layer() const {
	return _texture_layer;
}

void VoxelBlockyModel::set_pipe_group(const String &group) {
	_pipe_group = group;
}

String VoxelBlockyModel::get_pipe_group() const {
	return _pipe_group;
}

void VoxelBlockyModel::set_pipe_acceptor_group(const String &group) {
	_pipe_acceptor_group = group;
}

String VoxelBlockyModel::get_pipe_acceptor_group() const {
	return _pipe_acceptor_group;
}

void VoxelBlockyModel::set_pipe_radius(float radius) {
	_pipe_radius = math::clamp(radius, 0.05f, 0.49f);
}

float VoxelBlockyModel::get_pipe_radius() const {
	return _pipe_radius;
}

static uint32_t hash_pipe_group_fnv1a(const String &s) {
	if (s.is_empty()) {
		return 0;
	}
	const CharString utf8 = s.utf8();
	const char *data = utf8.get_data();
	uint32_t h = 2166136261u;
	for (int i = 0; i < utf8.length(); ++i) {
		h ^= static_cast<uint8_t>(data[i]);
		h *= 16777619u;
	}
	return h == 0 ? 1u : h;
}

void VoxelBlockyModel::set_surface_count(unsigned int new_count) {
	new_count = math::min(static_cast<uint32_t>(new_count), MAX_SURFACES);
	if (new_count != _surface_count) {
		_surface_count = new_count;
#ifdef TOOLS_ENABLED
		notify_property_list_changed();
#endif
	}
}

void VoxelBlockyModel::set_collision_mask(uint32_t mask) {
	_collision_mask = mask;
}

void VoxelBlockyModel::bake(blocky::ModelBakingContext &ctx) const {
	// TODO That's a bit iffy, design something better?
	// The following logic must run after derived classes, should not be called directly

	blocky::BakedModel &baked_data = ctx.model;
	blocky::MaterialIndexer &materials = ctx.material_indexer;

	// baked_data.contributes_to_ao is set by the side culling phase
	baked_data.transparency_index = _transparency_index;
	baked_data.culls_neighbors = _culls_neighbors;
	baked_data.color = _color;
	baked_data.is_random_tickable = _random_tickable;
	baked_data.box_collision_mask = _collision_mask;
	baked_data.tags_mask = _tags_mask;
	baked_data.box_collision_aabbs = _collision_aabbs;
	baked_data.lod_skirts = _lod_skirts;
	baked_data.light_emission = _light_emission;
	baked_data.light_filter = _light_filter;
	if (_light_emission > 0) {
		const uint8_t r = static_cast<uint8_t>(math::clamp(int(Math::round(_light_emission_color.r * _light_emission)), 0, 15));
		const uint8_t g = static_cast<uint8_t>(math::clamp(int(Math::round(_light_emission_color.g * _light_emission)), 0, 15));
		const uint8_t b = static_cast<uint8_t>(math::clamp(int(Math::round(_light_emission_color.b * _light_emission)), 0, 15));
		baked_data.light_emission_rgb = VoxelLightColor::pack(r, g, b);
	} else {
		baked_data.light_emission_rgb = 0;
	}
	baked_data.texture_layer = _texture_layer;
	baked_data.pipe_group_hash = hash_pipe_group_fnv1a(_pipe_group);
	baked_data.pipe_acceptor_hash = hash_pipe_group_fnv1a(_pipe_acceptor_group);
	baked_data.pipe_radius = _pipe_radius;

	blocky::BakedModel::Model &model = baked_data.model;

	// Note: mesh rotation is not implemented here, it is done in derived classes.

	// Set empty sides mask
	model.empty_sides_mask = 0;
	for (unsigned int side = 0; side < Cube::SIDE_COUNT; ++side) {
		if (!zylann::voxel::is_empty(model.sides_surfaces[side])) {
			continue;
		}
		model.empty_sides_mask |= (1 << side);
	}

	// Assign material overrides if any
	for (unsigned int surface_index = 0; surface_index < model.surface_count; ++surface_index) {
		if (surface_index < _surface_count) {
			const SurfaceParams &surface_params = _surface_params[surface_index];

			blocky::BakedModel::Surface &surface = model.surfaces[surface_index];

			if (surface_params.material_override.is_valid()) {
				const unsigned int material_index = materials.get_or_create_index(surface_params.material_override);
				surface.material_id = material_index;
			}

			surface.collision_enabled = surface_params.collision_enabled;
		}
	}
}

TypedArray<AABB> VoxelBlockyModel::_b_get_collision_aabbs() const {
	TypedArray<AABB> array;
	array.resize(_collision_aabbs.size());
	for (size_t i = 0; i < _collision_aabbs.size(); ++i) {
		array[i] = _collision_aabbs[i];
	}
	return array;
}

void VoxelBlockyModel::_b_set_collision_aabbs(TypedArray<AABB> array) {
	for (int i = 0; i < array.size(); ++i) {
		const Variant v = array[i];
		// ERR_FAIL_COND(v.get_type() != Variant::AABB);
		// TODO "Add Element" in the Godot Array inspector always adds a null element even if the array is typed!
		if (v.get_type() != Variant::AABB) {
			ZN_PRINT_WARNING(
					format("Item {} of the array is not an AABB (found {}). It will be replaced.",
						   i,
						   Variant::get_type_name(v.get_type()))
			);
			array[i] = AABB(Vector3(), Vector3(1, 1, 1));
		}
	}
	_collision_aabbs.resize(array.size());
	for (int i = 0; i < array.size(); ++i) {
		const AABB aabb = array[i];
		_collision_aabbs[i] = aabb;
	}
	emit_changed();
}

unsigned int VoxelBlockyModel::get_collision_aabb_count() const {
	return _collision_aabbs.size();
}

void VoxelBlockyModel::set_collision_aabb(unsigned int i, AABB aabb) {
	ZN_ASSERT_RETURN(i < _collision_aabbs.size());
	_collision_aabbs[i] = aabb;
}

void VoxelBlockyModel::set_collision_aabbs(Span<const AABB> aabbs) {
	_collision_aabbs.resize(aabbs.size());
	for (unsigned int i = 0; i < aabbs.size(); ++i) {
		_collision_aabbs[i] = aabbs[i];
	}
}

void VoxelBlockyModel::set_random_tickable(bool rt) {
	_random_tickable = rt;
}

bool VoxelBlockyModel::is_random_tickable() const {
	return _random_tickable;
}

void VoxelBlockyModel::set_tags_mask(const uint32_t mask) {
	_tags_mask = mask;
}

uint32_t VoxelBlockyModel::get_tags_mask() const {
	return _tags_mask;
}

#ifdef TOOLS_ENABLED

void VoxelBlockyModel::get_configuration_warnings(PackedStringArray &out_warnings) const {
	// May have implementations in subclasses
}

#endif

bool VoxelBlockyModel::is_empty() const {
	ZN_PRINT_ERROR("Not implemented");
	// Implemented in child classes
	return true;
}

void VoxelBlockyModel::copy_base_properties_from(const VoxelBlockyModel &src) {
	_surface_params = src._surface_params;
	// _surface_count = src._surface_count;
	_transparency_index = src._transparency_index;
	_culls_neighbors = src._culls_neighbors;
	_random_tickable = src._random_tickable;
	_color = src._color;
	_collision_aabbs = src._collision_aabbs;
	_collision_mask = src._collision_mask;
	_light_emission = src._light_emission;
	_light_filter = src._light_filter;
	_light_emission_color = src._light_emission_color;
	_texture_layer = src._texture_layer;
	_pipe_group = src._pipe_group;
	_pipe_acceptor_group = src._pipe_acceptor_group;
	_pipe_radius = src._pipe_radius;
}

Ref<Mesh> VoxelBlockyModel::get_preview_mesh() const {
	ZN_PRINT_ERROR("Not implemented");
	// Implemented in child classes
	return Ref<Mesh>();
}

Ref<Mesh> VoxelBlockyModel::make_mesh_from_baked_data(
		const blocky::BakedModel &baked_data,
		const bool tangents_enabled
) {
	return make_mesh_from_baked_data(
			to_span(baked_data.model.surfaces),
			to_span(baked_data.model.sides_surfaces),
			baked_data.color,
			tangents_enabled
	);
}

Ref<Mesh> VoxelBlockyModel::make_mesh_from_baked_data(
		Span<const blocky::BakedModel::Surface> inner_surfaces,
		Span<const FixedArray<blocky::BakedModel::SideSurface, blocky::MAX_SURFACES>> sides_surfaces,
		const Color model_color,
		const bool tangents_enabled
) {
	Ref<ArrayMesh> mesh;
	mesh.instantiate();

	for (unsigned int surface_index = 0; surface_index < inner_surfaces.size(); ++surface_index) {
		const blocky::BakedModel::Surface &surface = inner_surfaces[surface_index];

		// Get vertex and index count in the surface
		unsigned int vertex_count = surface.positions.size();
		unsigned int index_count = surface.indices.size();
		for (const FixedArray<blocky::BakedModel::SideSurface, blocky::MAX_SURFACES> &side_surfaces : sides_surfaces) {
			const blocky::BakedModel::SideSurface &side_surface = side_surfaces[surface_index];
			vertex_count += side_surface.positions.size();
			index_count += side_surface.indices.size();
		}

		// Godot doesn't like being given empty arrays when adding a surface to a mesh
		if (index_count == 0) {
			continue;
		}

		// Allocate surface arrays

		PackedVector3Array vertices;
		PackedVector3Array normals;
		PackedFloat32Array tangents;
		PackedColorArray colors;
		PackedVector2Array uvs;

		vertices.resize(vertex_count);
		normals.resize(vertex_count);
		if (tangents_enabled) {
			tangents.resize(vertex_count * 4);
		}
		colors.resize(vertex_count);
		uvs.resize(vertex_count);

		PackedInt32Array indices;
		indices.resize(index_count);

		Span<Vector3> vertices_w(vertices.ptrw(), vertices.size());
		Span<Vector3> normals_w(normals.ptrw(), normals.size());
		Span<float> tangents_w;
		if (tangents_enabled) {
			tangents_w = Span<float>(tangents.ptrw(), tangents.size());
		}
		Span<Color> colors_w(colors.ptrw(), colors.size());
		Span<Vector2> uvs_w(uvs.ptrw(), uvs.size());
		Span<int> indices_w(indices.ptrw(), indices.size());

		// Populate arrays

		unsigned int vi = 0;
		unsigned int ti = 0;
		unsigned int ii = 0;

		for (unsigned int i = 0; i < surface.positions.size(); ++i) {
			vertices_w[vi] = to_vec3(surface.positions[i]);
			normals_w[vi] = to_vec3(surface.normals[i]);
			colors_w[vi] = model_color;
			uvs_w[vi] = to_vec2(surface.uvs[i]);
			++vi;
		}
		if (tangents_enabled) {
			for (unsigned int i = 0; i < surface.tangents.size(); ++i) {
				tangents_w[ti] = surface.tangents[i];
				++ti;
			}
		}
		for (unsigned int i = 0; i < surface.indices.size(); ++i) {
			indices_w[ii] = surface.indices[i];
			++ii;
		}

		for (unsigned int side = 0; side < sides_surfaces.size(); ++side) {
			const blocky::BakedModel::SideSurface &side_surface = sides_surfaces[side][surface_index];
			Span<const Vector3f> side_positions = to_span(side_surface.positions);
			Span<const Vector2f> side_uvs = to_span(side_surface.uvs);
			Span<const int> side_indices = to_span(side_surface.indices);
			Span<const float> side_tangents = to_span(side_surface.tangents);
			const Vector3 side_normal = to_vec3(Cube::g_side_normals[side]);

			const unsigned int vi0 = vi;

			for (unsigned int i = 0; i < side_positions.size(); ++i) {
				vertices_w[vi] = to_vec3(side_positions[i]);
				normals_w[vi] = side_normal;
				colors_w[vi] = model_color;
				uvs_w[vi] = to_vec2(side_uvs[i]);
				++vi;
			}
			if (tangents_enabled) {
				for (unsigned int i = 0; i < side_tangents.size(); ++i) {
					tangents_w[ti] = side_tangents[i];
					++ti;
				}
			}
			for (unsigned int i = 0; i < side_indices.size(); ++i) {
				indices_w[ii] = vi0 + side_indices[i];
				++ii;
			}
		}

		Array arrays;
		arrays.resize(Mesh::ARRAY_MAX);
		arrays[Mesh::ARRAY_VERTEX] = vertices;
		arrays[Mesh::ARRAY_NORMAL] = normals;
		arrays[Mesh::ARRAY_TEX_UV] = uvs;
		arrays[Mesh::ARRAY_COLOR] = colors;
		if (tangents_enabled) {
			arrays[Mesh::ARRAY_TANGENT] = tangents;
		}
		arrays[Mesh::ARRAY_INDEX] = indices;

		mesh->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, arrays);
	}

	return mesh;
}

void VoxelBlockyModel::rotate_collision_boxes_90(math::Axis axis, bool clockwise) {
	for (AABB &aabb : _collision_aabbs) {
		// Make it centered, rotation axis is the center of the voxel
		aabb.position -= Vector3(0.5, 0.5, 0.5);

		FixedArray<Vector3f, 2> points;
		points[0] = to_vec3f(aabb.position);
		points[1] = to_vec3f(aabb.position + aabb.size);
		// TODO Move Axis enum outside of vectors?
		math::rotate_90(to_span(points), math::Axis(axis), clockwise);
		const Vector3f min_pos = math::min(points[0], points[1]);
		const Vector3f max_pos = math::max(points[0], points[1]);
		aabb = AABB(to_vec3(min_pos), to_vec3(max_pos - min_pos));

		aabb.position += Vector3(0.5, 0.5, 0.5);
	}
}

void VoxelBlockyModel::rotate_collision_boxes_ortho(math::OrthoBasis ortho_basis) {
	Basis basis(to_vec3(ortho_basis.x), to_vec3(ortho_basis.y), to_vec3(ortho_basis.z));

	for (AABB &aabb : _collision_aabbs) {
		// Make it centered, rotation axis is the center of the voxel
		aabb.position -= Vector3(0.5, 0.5, 0.5);

		const Vector3 p0 = basis.xform(aabb.position);
		const Vector3 p1 = basis.xform(aabb.position + aabb.size);

		const Vector3 min_pos = math::min(p0, p1);
		const Vector3 max_pos = math::max(p0, p1);
		aabb = AABB(min_pos, max_pos - min_pos);

		aabb.position += Vector3(0.5, 0.5, 0.5);
	}
}

void VoxelBlockyModel::set_mesh_ortho_rotation_index(int i) {
	ZN_ASSERT_RETURN(i >= 0 && i < math::ORTHOGONAL_BASIS_COUNT);
	if (i != int(_mesh_ortho_rotation)) {
		_mesh_ortho_rotation = i;
	}
}

int VoxelBlockyModel::get_mesh_ortho_rotation_index() const {
	return _mesh_ortho_rotation;
}

void VoxelBlockyModel::rotate_90(math::Axis axis, bool clockwise) {
	math::OrthoBasis ortho_basis = math::get_ortho_basis_from_index(_mesh_ortho_rotation);
	ortho_basis.rotate_90(axis, clockwise);
	_mesh_ortho_rotation = math::get_index_from_ortho_basis(ortho_basis);

	rotate_collision_boxes_90(axis, clockwise);

	emit_changed();
}

void VoxelBlockyModel::rotate_ortho(math::OrthoBasis p_ortho_basis) {
	math::OrthoBasis ortho_basis = math::get_ortho_basis_from_index(_mesh_ortho_rotation);
	ortho_basis = p_ortho_basis * ortho_basis;
	_mesh_ortho_rotation = math::get_index_from_ortho_basis(ortho_basis);

	rotate_collision_boxes_ortho(p_ortho_basis);

	emit_changed();
}

void VoxelBlockyModel::_b_rotate_90(Vector3i::Axis axis, bool clockwise) {
	ERR_FAIL_INDEX(axis, Vector3i::AXIS_COUNT);
	rotate_90(math::Axis(axis), clockwise);
}

TypedArray<VoxelBlockyModel> VoxelBlockyModel::_b_get_variants() const {
	TypedArray<VoxelBlockyModel> array;
	array.resize(_variants.size());
	for (size_t i = 0; i < _variants.size(); ++i) {
		array[i] = _variants[i];
	}
	return array;
}

void VoxelBlockyModel::_b_set_variants(TypedArray<VoxelBlockyModel> array) {
	unsigned int count = array.size();
	if (count > MAX_VARIANTS) {
		ZN_PRINT_ERROR(format("Setting more than {} variants is not supported (received {}). Extra variants will be ignored.", MAX_VARIANTS, array.size()));
		count = MAX_VARIANTS;
	}
	_variants.resize(count);
	for (unsigned int i = 0; i < count; ++i) {
		_variants[i] = array[i];
	}
	emit_changed();
}

// void ortho_simplify(Span<const Vector3f> vertices, Span<const int> indices, StdVector<int> &output) {
// TODO Optimization: implement mesh simplification based on axis-aligned triangles.
// It could be very effective on mesh collisions with the blocky mesher.
// }

void VoxelBlockyModel::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_color", "color"), &VoxelBlockyModel::set_color);
	ClassDB::bind_method(D_METHOD("get_color"), &VoxelBlockyModel::get_color);

	ClassDB::bind_method(
			D_METHOD("set_material_override", "index", "material"), &VoxelBlockyModel::set_material_override
	);
	ClassDB::bind_method(D_METHOD("get_material_override", "index"), &VoxelBlockyModel::get_material_override);

	ClassDB::bind_method(
			D_METHOD("set_transparency_index", "transparency_index"), &VoxelBlockyModel::set_transparency_index
	);
	ClassDB::bind_method(D_METHOD("get_transparency_index"), &VoxelBlockyModel::get_transparency_index);

	ClassDB::bind_method(D_METHOD("set_culls_neighbors", "culls_neighbors"), &VoxelBlockyModel::set_culls_neighbors);
	ClassDB::bind_method(D_METHOD("get_culls_neighbors"), &VoxelBlockyModel::get_culls_neighbors);

	ClassDB::bind_method(D_METHOD("is_random_tickable"), &VoxelBlockyModel::is_random_tickable);
	ClassDB::bind_method(D_METHOD("set_random_tickable"), &VoxelBlockyModel::set_random_tickable);

	ClassDB::bind_method(D_METHOD("get_tags_mask"), &VoxelBlockyModel::get_tags_mask);
	ClassDB::bind_method(D_METHOD("set_tags_mask"), &VoxelBlockyModel::set_tags_mask);

	ClassDB::bind_method(
			D_METHOD("set_mesh_collision_enabled", "surface_index", "enabled"),
			&VoxelBlockyModel::set_mesh_collision_enabled
	);
	ClassDB::bind_method(
			D_METHOD("is_mesh_collision_enabled", "surface_index"), &VoxelBlockyModel::is_mesh_collision_enabled
	);

	ClassDB::bind_method(D_METHOD("set_collision_aabbs", "aabbs"), &VoxelBlockyModel::_b_set_collision_aabbs);
	ClassDB::bind_method(D_METHOD("get_collision_aabbs"), &VoxelBlockyModel::_b_get_collision_aabbs);

	ClassDB::bind_method(D_METHOD("set_collision_mask", "mask"), &VoxelBlockyModel::set_collision_mask);
	ClassDB::bind_method(D_METHOD("get_collision_mask"), &VoxelBlockyModel::get_collision_mask);

	ClassDB::bind_method(
			D_METHOD("set_mesh_ortho_rotation_index", "i"), &VoxelBlockyModel::set_mesh_ortho_rotation_index
	);
	ClassDB::bind_method(D_METHOD("get_mesh_ortho_rotation_index"), &VoxelBlockyModel::get_mesh_ortho_rotation_index);

	// Bound for editor purposes
	ClassDB::bind_method(D_METHOD("rotate_90", "axis", "clockwise"), &VoxelBlockyModel::_b_rotate_90);

	ClassDB::bind_method(D_METHOD("set_lod_skirts_enabled", "enabled"), &VoxelBlockyModel::set_lod_skirts_enabled);
	ClassDB::bind_method(D_METHOD("get_lod_skirts_enabled"), &VoxelBlockyModel::get_lod_skirts_enabled);

	ClassDB::bind_method(D_METHOD("set_light_emission", "emission"), &VoxelBlockyModel::set_light_emission);
	ClassDB::bind_method(D_METHOD("get_light_emission"), &VoxelBlockyModel::get_light_emission);
	ClassDB::bind_method(D_METHOD("set_light_filter", "filter"), &VoxelBlockyModel::set_light_filter);
	ClassDB::bind_method(D_METHOD("get_light_filter"), &VoxelBlockyModel::get_light_filter);
	ClassDB::bind_method(
			D_METHOD("set_light_emission_color", "color"), &VoxelBlockyModel::set_light_emission_color
	);
	ClassDB::bind_method(D_METHOD("get_light_emission_color"), &VoxelBlockyModel::get_light_emission_color);

	ClassDB::bind_method(D_METHOD("set_texture_layer", "layer"), &VoxelBlockyModel::set_texture_layer);
	ClassDB::bind_method(D_METHOD("get_texture_layer"), &VoxelBlockyModel::get_texture_layer);
	ClassDB::bind_method(D_METHOD("set_pipe_group", "group"), &VoxelBlockyModel::set_pipe_group);
	ClassDB::bind_method(D_METHOD("get_pipe_group"), &VoxelBlockyModel::get_pipe_group);
	ClassDB::bind_method(D_METHOD("set_pipe_acceptor_group", "group"), &VoxelBlockyModel::set_pipe_acceptor_group);
	ClassDB::bind_method(D_METHOD("get_pipe_acceptor_group"), &VoxelBlockyModel::get_pipe_acceptor_group);
	ClassDB::bind_method(D_METHOD("set_pipe_radius", "radius"), &VoxelBlockyModel::set_pipe_radius);
	ClassDB::bind_method(D_METHOD("get_pipe_radius"), &VoxelBlockyModel::get_pipe_radius);

	ClassDB::bind_method(D_METHOD("set_variants", "variants"), &VoxelBlockyModel::_b_set_variants);
	ClassDB::bind_method(D_METHOD("get_variants"), &VoxelBlockyModel::_b_get_variants);

	// TODO Update to StringName in Godot 4
	ADD_PROPERTY(PropertyInfo(Variant::COLOR, "color"), "set_color", "get_color");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "transparency_index"), "set_transparency_index", "get_transparency_index");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "culls_neighbors"), "set_culls_neighbors", "get_culls_neighbors");
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "random_tickable"), "set_random_tickable", "is_random_tickable");

	ADD_GROUP("Light", "");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "light_emission", PROPERTY_HINT_RANGE, "0,15,1"), "set_light_emission", "get_light_emission");
	ADD_PROPERTY(PropertyInfo(Variant::COLOR, "light_emission_color", PROPERTY_HINT_COLOR_NO_ALPHA), "set_light_emission_color", "get_light_emission_color");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "light_filter", PROPERTY_HINT_RANGE, "0,15,1"), "set_light_filter", "get_light_filter");
	ADD_PROPERTY(PropertyInfo(Variant::INT, "texture_layer"), "set_texture_layer", "get_texture_layer");
	ADD_GROUP("Pipe connection", "pipe_");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "pipe_group"), "set_pipe_group", "get_pipe_group");
	ADD_PROPERTY(PropertyInfo(Variant::STRING, "pipe_acceptor_group"), "set_pipe_acceptor_group", "get_pipe_acceptor_group");
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "pipe_radius", PROPERTY_HINT_RANGE, "0.05,0.49,0.01"), "set_pipe_radius", "get_pipe_radius");

	// TODO This is not supposed to be 3D layers.
	// But I used it anyways because `PROPERTY_HINT_FLAGS` is inadequate and Godot exposes no way to make custom layers.
	// We could make our own but that is a lot of work.
	ADD_PROPERTY(
			PropertyInfo(Variant::INT, "tags_mask", PROPERTY_HINT_LAYERS_3D_PHYSICS), "set_tags_mask", "get_tags_mask"
	);

	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "lod_skirts_enabled"), "set_lod_skirts_enabled", "get_lod_skirts_enabled");

	ADD_PROPERTY(
			PropertyInfo(
					Variant::ARRAY,
					"variants",
					PROPERTY_HINT_ARRAY_TYPE,
					MAKE_RESOURCE_TYPE_HINT(VoxelBlockyModel::get_class_static())
			),
			"set_variants",
			"get_variants"
	);

	ADD_GROUP("Box collision", "");

	// TODO What is the syntax `number:` in `hint_string` with `ARRAY`? It's old, hard to search usages in Godot's
	// codebase, and I can't find it anywhere in the documentation
	ADD_PROPERTY(
			PropertyInfo(
					Variant::ARRAY, "collision_aabbs", PROPERTY_HINT_TYPE_STRING, String::num_int64(Variant::AABB) + ":"
			),
			"set_collision_aabbs",
			"get_collision_aabbs"
	);
	ADD_PROPERTY(
			// TODO This collision mask might not actually be related to Godot standard physics.
			// It is mostly used in voxel raycasts, box collision and maybe other things
			PropertyInfo(Variant::INT, "collision_mask", PROPERTY_HINT_LAYERS_3D_PHYSICS),
			"set_collision_mask",
			"get_collision_mask"
	);

	// Note: rotation property is currently exposed only in derived classes.
	// It will not necessarily be supported by all derived classes.

	BIND_ENUM_CONSTANT(SIDE_NEGATIVE_X);
	BIND_ENUM_CONSTANT(SIDE_POSITIVE_X);
	BIND_ENUM_CONSTANT(SIDE_NEGATIVE_Y);
	BIND_ENUM_CONSTANT(SIDE_POSITIVE_Y);
	BIND_ENUM_CONSTANT(SIDE_NEGATIVE_Z);
	BIND_ENUM_CONSTANT(SIDE_POSITIVE_Z);
	BIND_ENUM_CONSTANT(SIDE_COUNT);
}

} // namespace zylann::voxel
