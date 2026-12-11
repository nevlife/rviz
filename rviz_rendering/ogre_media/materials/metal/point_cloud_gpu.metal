// Metal version of glsl130/point_cloud_gpu.vert: draws PointCloud2 records straight from the
// message bytes. The records are read from the vertex buffer by index rather than through
// vertex attributes, so integer and packed color fields come out bit for bit
// (cloud_layout: record pitch, x, y, z offsets; cloud_fields: color and size field offsets).
// BILLBOARD: one instance per point over the template quad in buffer 0, records in buffer 1.
// Otherwise one point per record in buffer 0.
// Defines as in the GLSL program: BILLBOARD, DEPTH_FADE, WITH_DEPTH, NO_COLOR, PICK_INDEX, EXACT.
// EXACT uses correctly rounded division; Metal's fast math may still contract other operations.

using namespace metal;

struct Corner
{
  float4 position [[attribute(0)]];
};

// Same as in point_cloud.metal, so the fragment programs there accept it.
struct VertexOut
{
  float4 position [[position]];
  float4 colour;
  float4 uv;
  float depth;
  float is_point;
  float point_size [[point_size]];
};

struct Uniforms
{
  float4x4 worldviewproj_matrix;
  float4x4 worldview_matrix;
  float4x4 projection_matrix;
  float4 camera_pos;
  float4 auto_size;
  float4 size;
  float4 size_field;
  float4 size_range;
  float4 color_mode;
  float4 color_range;
  float4 color_a;
  float4 color_b;
  float4 color_axis;
  float4 viewport_height;
  float4 alpha;
  float4 cloud_layout;
  float4 cloud_fields;
};

typedef device const uchar * Record;

static uint readU32(Record p)
{
  return uint(p[0]) | (uint(p[1]) << 8) | (uint(p[2]) << 16) | (uint(p[3]) << 24);
}

static float readF32(Record p)
{
  return as_type<float>(readU32(p));
}

// Field types of PointCloud::GpuColor::FieldType: FLOAT32, UINT8, UINT16, UINT32.
static float fieldValue(Record field, int type)
{
  if (type == 0) {
    return readF32(field);
  } else if (type == 1) {
    return float(field[0]);
  } else if (type == 2) {
    return float(uint(field[0]) | (uint(field[1]) << 8));
  }
  return float(readU32(field));
}

static float divideValue(float a, float b)
{
#ifdef EXACT
  return precise::divide(a, b);
#else
  return a / b;
#endif
}

static float sizeScale(constant Uniforms & u, Record record)
{
  float v = fieldValue(record + uint(u.cloud_fields.y), int(u.size_field.y));
  float t = u.size_range.y > 0.0 ? (v - u.size_range.x) / u.size_range.y : 0.0;
  t = isnan(t) ? 0.0 : clamp(t, 0.0, 1.0);
  return mix(u.size_field.z, u.size_field.w, t);
}

static float3 rainbow(float value)
{
  value = clamp(value, 0.0, 1.0);
  float h = value * 5.0 + 1.0;
  int i = int(floor(h));
  float f = h - float(i);
  if ((i & 1) == 0) {
    f = 1.0 - f;
  }
  float n = 1.0 - f;
  if (i <= 1) {
    return float3(n, 0.0, 1.0);
  } else if (i == 2) {
    return float3(0.0, n, 1.0);
  } else if (i == 3) {
    return float3(0.0, 1.0, n);
  } else if (i == 4) {
    return float3(n, 1.0, 0.0);
  }
  return float3(1.0, n, 0.0);
}

// As the CPU path: computed colors are truncated to bytes like Ogre::ColourValue::getAsBYTE.
static float4 pointColor(constant Uniforms & u, Record record, float3 p)
{
  int source = int(u.color_mode.x);
  if (source == 0) {
    return u.color_a;
  }
  Record field = record + uint(u.cloud_fields.x);
  if (source >= 3) {
    float a = source == 4 ? float(field[3]) : 255.0;
    return float4(float(field[2]), float(field[1]), float(field[0]), a) / 255.0;
  }
  float v = source == 2 ?
    u.color_axis.x * p.x + u.color_axis.y * p.y + u.color_axis.z * p.z + u.color_axis.w :
    fieldValue(field, int(u.color_mode.y));
  float t = divideValue(v - u.color_range.x, u.color_range.y);
  float3 c;
  if (u.color_mode.z > 0.5) {
    float value = 1.0 - t;
    if (u.color_mode.w > 0.5) {
      value = 1.0 - value;
    }
    c = rainbow(value);
  } else {
    float n = clamp(t, 0.0, 1.0);
    c = u.color_b.rgb * n + u.color_a.rgb * (1.0 - n);
  }
  return float4(floor(c * 255.0) / 255.0, 1.0);
}

#ifdef DEPTH_FADE
static float hash21(float3 p)
{
  p = fract(p * 0.3183099 + 0.1);
  p *= 17.0;
  return fract(p.x * p.y * p.z * (p.x + p.y + p.z));
}
#endif

vertex VertexOut point_cloud_gpu_vp(
#ifdef BILLBOARD
  Corner corner [[stage_in]], uint index [[instance_id]],
  device const uchar * cloud [[buffer(1)]],
#else
  uint index [[vertex_id]], device const uchar * cloud [[buffer(0)]],
#endif
  constant Uniforms & u [[buffer(CONST_SLOT_START)]])
{
  Record record = cloud + index * uint(u.cloud_layout.x);
  float3 p = float3(
    readF32(record + uint(u.cloud_layout.y)), readF32(record + uint(u.cloud_layout.z)),
    readF32(record + uint(u.cloud_layout.w)));

  VertexOut out;
  out.uv = float4(0.0);
  out.depth = 0.0;
  out.point_size = 1.0;
#ifdef BILLBOARD
  out.is_point = 0.0;
  float3 at = normalize(u.camera_pos.xyz - p);
  float3 right = cross(float3(0.0, 1.0, 0.0), at);
  float3 up = normalize(cross(at, right));
  right = normalize(right);
  float4 size_factor = (1.0 - u.auto_size.x + u.auto_size.x * p.z) * u.size;
  if (u.size_field.x > 0.5) {
    size_factor *= sizeScale(u, record);
  }
  float4 s = corner.position * size_factor;
  float4 pos = float4(p, corner.position.w) + float4(s.x * right + s.y * up, 0.0);
  out.uv = corner.position + float4(0.5, 0.5, 0.0, 0.0);
#else
  out.is_point = 1.0;
  float4 pos = float4(p, 1.0);
  float point_size = u.size.x;
  if (u.size_field.x > 0.5) {
    point_size *= sizeScale(u, record);
  }
#ifdef DEPTH_FADE
  const float MAX_PIXEL_SIZE = 100.0;
  float view_depth = -(u.worldview_matrix * pos).z;
  // m[3][3] is 0 for a perspective projection and 1 for an orthographic one.
  bool is_ortho = u.projection_matrix[3][3] > 0.5;
  point_size *= u.projection_matrix[1][1] / (is_ortho ? 1.0 : view_depth) *
    (u.viewport_height.x * 0.5);
  out.point_size = clamp(point_size, 1.0, MAX_PIXEL_SIZE);
#else
  out.point_size = point_size;
#endif
#endif

  bool hidden = any(isnan(p)) || any(isinf(p));
#ifdef DEPTH_FADE
  hidden = hidden || view_depth < 1e-6;
#endif
  out.position = hidden ? float4(0.0, 0.0, 2.0, 1.0) : u.worldviewproj_matrix * pos;

#if defined(PICK_INDEX)
  uint id = index + 1;
  out.colour = float4(float((id >> 16) & 0xFF), float((id >> 8) & 0xFF), float(id & 0xFF), 255.0) /
    255.0;
#elif defined(WITH_DEPTH) || defined(NO_COLOR)
  out.colour = float4(1.0);
#elif defined(DEPTH_FADE)
  const float MIN_ALPHA_THRESHOLD = 0.04;
  float4 color = pointColor(u, record, p);
  float final_alpha = color.a * u.alpha.x * clamp(point_size * point_size, 0.0, 1.0);
  if (final_alpha < MIN_ALPHA_THRESHOLD) {
    if (hash21(p) * MIN_ALPHA_THRESHOLD > final_alpha) {
      out.position = float4(0.0, 0.0, 2.0, 1.0);
    }
    final_alpha = MIN_ALPHA_THRESHOLD;
  }
  out.colour = float4(color.rgb, final_alpha);
#else
  out.colour = pointColor(u, record, p);
#endif

#ifdef WITH_DEPTH
  out.depth = -(u.worldview_matrix * pos).z;
#endif
  return out;
}
