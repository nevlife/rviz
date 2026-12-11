// Metal versions of the GLSL 1.20 point cloud programs (glsl120/, glsl120/nogp/), under the same
// program names in point_cloud.program so the material scripts stay the same.
// Vertex defines: RVIZ_WITH_DEPTH passes the view depth for the Depth scheme.
// Ogre's Metal render system ignores alpha_rejection, so the fragment programs discard what
// "alpha_rejection greater_equal 1" would reject.
// Point sprites: GL replaces the texture coordinates with the sprite coordinates; here the
// point programs set is_point and the fragment programs read [[point_coord]] instead.

using namespace metal;

enum
{
  POSITION = 0, COLOR = 3, TEXCOORD0 = 8
};

struct Vertex
{
  float4 position [[attribute(POSITION)]];
  float4 colour [[attribute(COLOR)]];
};

struct UvVertex
{
  float4 position [[attribute(POSITION)]];
  float4 colour [[attribute(COLOR)]];
  float4 uv [[attribute(TEXCOORD0)]];
};

struct VertexOut
{
  float4 position [[position]];
  float4 colour;
  float4 uv;
  float depth;
  float is_point;
  float point_size [[point_size]];
};

struct FragmentIn
{
  float4 position [[position]];
  float4 colour;
  float4 uv;
  float depth;
  float is_point;
};

// Members are float4 or float4x4; scalar GLSL uniforms read .x.
struct VertexUniforms
{
  float4x4 worldviewproj_matrix;
  float4x4 worldview_matrix;
  float4x4 projection_matrix;
  float4 camera_pos;
  float4 size;
  float4 auto_size;
  float4 normal;
  float4 up;
  float4 alpha;
  float4 viewport_height;
};

struct FragmentUniforms
{
  float4 highlight;
  float4 alpha;
  float4 pick_color;
  float4 far_clip_distance;
};

constant float MIN_ALPHA = 1.0 / 255.0;

static VertexOut start(float4 colour)
{
  VertexOut out;
  out.colour = colour;
  out.uv = float4(0.0);
  out.depth = 0.0;
  out.is_point = 0.0;
  out.point_size = 1.0;
  return out;
}

static float viewDepth(constant VertexUniforms & u, float4 pos)
{
#ifdef RVIZ_WITH_DEPTH
  return -(u.worldview_matrix * pos).z;
#else
  return 0.0;
#endif
}

vertex VertexOut point_vp(
  Vertex in [[stage_in]], constant VertexUniforms & u [[buffer(CONST_SLOT_START)]])
{
  VertexOut out = start(in.colour);
  out.position = u.worldviewproj_matrix * in.position;
  out.point_size = u.size.x;
  out.is_point = 1.0;
  out.depth = viewDepth(u, in.position);
  return out;
}

vertex VertexOut billboard_vp(
  UvVertex in [[stage_in]], constant VertexUniforms & u [[buffer(CONST_SLOT_START)]])
{
  float3 at = normalize(u.camera_pos.xyz - in.position.xyz);
  float3 right = cross(float3(0.0, 1.0, 0.0), at);
  // Looking along the Y axis makes right zero; use the Z axis instead.
  if (dot(right, right) < 1e-12) {
    right = cross(float3(0.0, 0.0, 1.0), at);
  }
  float3 up = normalize(cross(at, right));
  right = normalize(right);
  float4 size_factor = (1.0 - u.auto_size.x + u.auto_size.x * in.position.z) * u.size;
  float4 s = in.uv * size_factor;
  float4 pos = in.position + float4(s.x * right + s.y * up, 0.0);
  VertexOut out = start(in.colour);
  out.position = u.worldviewproj_matrix * pos;
  out.uv = in.uv + float4(0.5, 0.5, 0.0, 0.0);
  out.depth = viewDepth(u, pos);
  return out;
}

vertex VertexOut billboard_tile_vp(
  UvVertex in [[stage_in]], constant VertexUniforms & u [[buffer(CONST_SLOT_START)]])
{
  float3 right = cross(u.up.xyz, u.normal.xyz);
  float4 s = in.uv * u.size;
  float4 pos = in.position + float4(s.x * right + s.y * u.up.xyz, 0.0);
  VertexOut out = start(in.colour);
  out.position = u.worldviewproj_matrix * pos;
  out.uv = in.uv + float4(0.5, 0.5, 0.0, 0.0);
  out.depth = viewDepth(u, pos);
  return out;
}

vertex VertexOut box_vp(
  UvVertex in [[stage_in]], constant VertexUniforms & u [[buffer(CONST_SLOT_START)]])
{
  float4 size_factor = (1.0 - u.auto_size.x + u.auto_size.x * in.position.z) * u.size;
  float4 pos = in.position - in.uv * size_factor;
  pos.w = in.position.w;
  VertexOut out = start(in.colour);
  out.position = u.worldviewproj_matrix * pos;
  out.uv = in.uv;
  out.depth = viewDepth(u, pos);
  return out;
}

vertex VertexOut depth_vp(
  Vertex in [[stage_in]], constant VertexUniforms & u [[buffer(CONST_SLOT_START)]])
{
  VertexOut out = start(float4(1.0));
  out.position = u.worldviewproj_matrix * in.position;
  out.depth = -(u.worldview_matrix * in.position).z;
  return out;
}

static float hash21(float3 p)
{
  p = fract(p * 0.3183099 + 0.1);
  p *= 17.0;
  return fract(p.x * p.y * p.z * (p.x + p.y + p.z));
}

// As depth_fade_point.vert: the size follows a world size and the camera distance; points
// smaller than a pixel fade, and below MIN_ALPHA_THRESHOLD are thinned out at random.
vertex VertexOut depth_fade_point_vp(
  Vertex in [[stage_in]], constant VertexUniforms & u [[buffer(CONST_SLOT_START)]])
{
  const float MAX_PIXEL_SIZE = 100.0;
  const float MIN_ALPHA_THRESHOLD = 0.04;
  VertexOut out = start(in.colour);
  out.is_point = 1.0;
  out.position = u.worldviewproj_matrix * in.position;
  float depth = -(u.worldview_matrix * in.position).z;
  if (depth < 1e-6) {
    out.position.w = -1.0;
    return out;
  }
  bool is_ortho = u.projection_matrix[3][3] > 0.5;
  float pixel_size = u.size.x * u.projection_matrix[1][1] / (is_ortho ? 1.0 : depth) *
    (u.viewport_height.x * 0.5);
  out.point_size = clamp(pixel_size, 1.0, MAX_PIXEL_SIZE);
  float final_alpha = in.colour.a * u.alpha.x * clamp(pixel_size * pixel_size, 0.0, 1.0);
  if (final_alpha < MIN_ALPHA_THRESHOLD) {
    if (hash21(in.position.xyz) * MIN_ALPHA_THRESHOLD > final_alpha) {
      out.position.w = -1.0;
      return out;
    }
    final_alpha = MIN_ALPHA_THRESHOLD;
  }
  out.colour = float4(in.colour.rgb, final_alpha);
  return out;
}

static float2 corner(FragmentIn in, float2 point_coord)
{
  return (in.is_point > 0.5 ? point_coord : in.uv.xy) - 0.5;
}

static float4 keep(float4 colour)
{
  if (colour.a < MIN_ALPHA) {
    discard_fragment();
  }
  return colour;
}

static float4 circle(float4 colour, float2 a)
{
  float inside = ceil((0.25 - dot(a, a)) * 4.0);
  return keep(float4(colour.rgb, colour.a * inside));
}

// Normalized depth split into RGB, as pack_depth.frag.
static float4 packDepth(FragmentIn in, constant FragmentUniforms & u)
{
  float normalized_depth = in.depth / u.far_clip_distance.x;
  const float3 shift = float3(256.0 * 256.0, 256.0, 1.0);
  const float3 mask = float3(0.0, 1.0 / 256.0, 1.0 / 256.0);
  float3 depth_packed = fract(normalized_depth * shift);
  depth_packed -= depth_packed.xxy * mask;
  return float4(depth_packed.zyx, step(MIN_ALPHA, u.alpha.x));
}

static float3 highlighted(float3 colour, constant FragmentUniforms & u)
{
  return colour + colour * u.highlight.xyz;
}

fragment float4 flat_color_fp(
  FragmentIn in [[stage_in]], constant FragmentUniforms & u [[buffer(CONST_SLOT_START)]])
{
  return keep(float4(highlighted(in.colour.rgb, u), in.colour.a * u.alpha.x));
}

fragment float4 flat_color_no_alpha_fp(
  FragmentIn in [[stage_in]], constant FragmentUniforms & u [[buffer(CONST_SLOT_START)]])
{
  return keep(float4(highlighted(in.colour.rgb, u), in.colour.a));
}

fragment float4 flat_color_circle_fp(
  FragmentIn in [[stage_in]], float2 point_coord [[point_coord]],
  constant FragmentUniforms & u [[buffer(CONST_SLOT_START)]])
{
  return circle(
    float4(highlighted(in.colour.rgb, u), in.colour.a * u.alpha.x), corner(in, point_coord));
}

fragment float4 shaded_circle_fp(
  FragmentIn in [[stage_in]], float2 point_coord [[point_coord]],
  constant FragmentUniforms & u [[buffer(CONST_SLOT_START)]])
{
  float2 c = corner(in, point_coord);
  float a = (0.25 - dot(c, c)) * 4.0;
  float3 colour = mix(float3(0.8) * in.colour.rgb, in.colour.rgb, a);
  return keep(float4(highlighted(colour, u), u.alpha.x * ceil(a) * in.colour.a));
}

fragment float4 smooth_square_fp(
  FragmentIn in [[stage_in]], constant FragmentUniforms & u [[buffer(CONST_SLOT_START)]])
{
  float2 c = in.uv.xy - 0.5;
  float blend = smoothstep(-0.48, -0.45, c.y) * (1.0 - smoothstep(0.45, 0.48, c.y)) *
    smoothstep(-0.48, -0.45, c.x) * (1.0 - smoothstep(0.45, 0.48, c.x));
  float3 edge = sign(0.5 - length(in.colour.rgb)) * float3(0.2) + in.colour.rgb;
  float3 colour = blend * in.colour.rgb + edge * (1.0 - blend);
  return keep(float4(highlighted(colour, u), u.alpha.x * in.colour.a));
}

// A smooth square on each box face with a fixed lightness per face, as nogp/box.frag.
fragment float4 box_fp(
  FragmentIn in [[stage_in]], constant FragmentUniforms & u [[buffer(CONST_SLOT_START)]])
{
  float3 t = in.uv.xyz;
  float2 a;
  float l;
  if (t.z > 0.4999) {
    a = t.xy; l = 0.9;
  } else if (t.z < -0.4999) {
    a = t.xy; l = 0.5;
  } else if (t.x > 0.4999) {
    a = t.yz; l = 0.6;
  } else if (t.x < -0.4999) {
    a = t.yz; l = 0.6;
  } else if (t.y > 0.4999) {
    a = t.xz; l = 1.0;
  } else {
    a = t.xz; l = 0.4;
  }
  float blend = smoothstep(-0.48, -0.45, a.y) * (1.0 - smoothstep(0.45, 0.48, a.y)) *
    smoothstep(-0.48, -0.45, a.x) * (1.0 - smoothstep(0.45, 0.48, a.x));
  float3 colour = (0.5 + 0.5 * blend) * in.colour.rgb * l;
  return keep(float4(highlighted(colour, u), u.alpha.x * in.colour.a));
}

fragment float4 pass_color_fp(FragmentIn in [[stage_in]])
{
  return keep(in.colour);
}

fragment float4 pass_color_circle_fp(
  FragmentIn in [[stage_in]], float2 point_coord [[point_coord]])
{
  return circle(in.colour, corner(in, point_coord));
}

fragment float4 pickcolor_fp(
  FragmentIn in [[stage_in]], constant FragmentUniforms & u [[buffer(CONST_SLOT_START)]])
{
  return keep(u.pick_color);
}

fragment float4 pickcolor_circle_fp(
  FragmentIn in [[stage_in]], float2 point_coord [[point_coord]],
  constant FragmentUniforms & u [[buffer(CONST_SLOT_START)]])
{
  return circle(u.pick_color, corner(in, point_coord));
}

fragment float4 depth_fp(
  FragmentIn in [[stage_in]], constant FragmentUniforms & u [[buffer(CONST_SLOT_START)]])
{
  return keep(packDepth(in, u));
}

fragment float4 depth_circle_fp(
  FragmentIn in [[stage_in]], float2 point_coord [[point_coord]],
  constant FragmentUniforms & u [[buffer(CONST_SLOT_START)]])
{
  return circle(packDepth(in, u), corner(in, point_coord));
}

fragment float4 black_fp(FragmentIn in [[stage_in]])
{
  return float4(0.0);
}
