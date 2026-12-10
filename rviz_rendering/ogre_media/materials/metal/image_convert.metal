// Metal version of glsl150core/image_convert.vert and image_convert.frag: converts one raw
// image texel per output pixel into 8-bit RGB, as ROSImageTexture does on the CPU.
// mode 0: 16-bit gray through lut. 1: 32-bit float gray, (v - min) / range clamped to [0, 1].
// 2: 8-bit Bayer, 3: 16-bit Bayer, bilinear demosaic, values through lut
// (8-bit Bayer only when params.w is 1).
// params: x mode, y Bayer red column, z Bayer red row, w use lut for 8-bit Bayer.
// range: float mode min and max - min, each split into a high and a low float.
// Metal has no doubles, so there is no fp64 variant.

// No #include: Ogre resolves includes in its own resource groups, and Metal's run-time compiler
// includes metal_stdlib by itself.
using namespace metal;

// Attribute indices of Ogre's Metal render system (VERTEX_ATTRIBUTE_INDEX in OgreMetalProgram.mm).
enum
{
  POSITION = 0, NORMAL = 2, COLOR = 3, TEXCOORD0 = 8
};
#define IN(decl, sem) decl [[attribute(sem)]];

struct Vertex
{
  IN(float4 position, POSITION)
  IN(float4 uv0, TEXCOORD0)
};

struct VertexUniforms
{
  float4x4 worldviewproj_matrix;
};

struct Varyings
{
  float4 position [[position]];
  float4 tex_coord;
};

vertex Varyings image_convert_vp(
  Vertex in [[stage_in]], constant VertexUniforms & u [[buffer(CONST_SLOT_START)]])
{
  Varyings out;
  out.position = u.worldviewproj_matrix * in.position;
  out.tex_coord = in.uv0;
  return out;
}

struct FragmentUniforms
{
  float4 params;
  float4 range;
};

struct Source
{
  texture2d<float> raw;
  texture2d<float> lut;
  int2 size;
  int mode;
  bool lut_for_8bit;
};

static int texel(thread const Source & s, int2 p)
{
  float v = s.raw.read(uint2(clamp(p, int2(0), s.size - 1))).r;
  return int(v * (s.mode == 2 ? 255.0 : 65535.0) + 0.5);
}

static int lookup(thread const Source & s, int v)
{
  return int(s.lut.read(uint2(v & 255, v >> 8)).r * 255.0 + 0.5);
}

static int quantize(thread const Source & s, int v)
{
  if (s.mode == 3 || s.lut_for_8bit) {
    return lookup(s, v);
  }
  return clamp(v, 0, 255);
}

// Rounded mean of the valid neighbours at the given offsets.
static int average(thread const Source & s, int2 p, int2 a, int2 b, int2 c, int2 d, int n)
{
  int2 offsets[4] = {a, b, c, d};
  int sum = 0;
  int count = 0;
  for (int i = 0; i < n; ++i) {
    int2 q = p + offsets[i];
    if (all(q >= int2(0)) && all(q < s.size)) {
      sum += texel(s, q);
      count += 1;
    }
  }
  return count > 0 ? (sum + count / 2) / count : 0;
}

static float3 demosaic(thread const Source & s, int2 p, int2 red)
{
  int2 parity = p & 1;
  int c = texel(s, p);
  int cardinal = average(s, p, int2(0, -1), int2(0, 1), int2(-1, 0), int2(1, 0), 4);
  int diagonal = average(s, p, int2(-1, -1), int2(1, -1), int2(-1, 1), int2(1, 1), 4);
  int horizontal = average(s, p, int2(-1, 0), int2(1, 0), int2(0), int2(0), 2);
  int vertical = average(s, p, int2(0, -1), int2(0, 1), int2(0), int2(0), 2);
  int3 rgb;
  if (all(parity == red)) {
    rgb = int3(c, cardinal, diagonal);
  } else if (all(parity == 1 - red)) {
    rgb = int3(diagonal, cardinal, c);
  } else if (parity.y == red.y) {
    rgb = int3(horizontal, c, vertical);
  } else {
    rgb = int3(vertical, c, horizontal);
  }
  return float3(quantize(s, rgb.r), quantize(s, rgb.g), quantize(s, rgb.b)) / 255.0;
}

// Same arithmetic as ROSImageTexture::convertTo8bit in float. The NaN test looks at the bits
// because fast math, which Ogre leaves on, may drop isnan().
static float normalized(float v, float4 range)
{
  if ((as_type<uint>(v) & 0x7fffffffu) > 0x7f800000u || !(range.z + range.w > 0.0)) {
    return 0.0;
  }
  float t = precise::divide(v - range.x - range.y, range.z + range.w);
  if (!(t > 0.0)) {
    return 0.0;
  }
  return floor(min(t, 1.0) * 255.0) / 255.0;
}

fragment float4 image_convert_fp(
  Varyings in [[stage_in]],
  constant FragmentUniforms & u [[buffer(CONST_SLOT_START)]],
  texture2d<float> raw [[texture(0)]],
  texture2d<float> lut [[texture(1)]])
{
  Source s = {raw, lut, int2(raw.get_width(), raw.get_height()), int(u.params.x),
    u.params.w > 0.5};
  int2 p = int2(in.tex_coord.xy * float2(s.size));
  float3 colour;
  if (s.mode == 0) {
    colour = float3(float(lookup(s, texel(s, p))) / 255.0);
  } else if (s.mode == 1) {
    colour = float3(normalized(raw.read(uint2(p)).r, u.range));
  } else {
    colour = demosaic(s, p, int2(int(u.params.y), int(u.params.z)));
  }
  return float4(colour, 1.0);
}
