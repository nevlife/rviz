// Stands in for the fixed-function pipeline on Metal, which Ogre does not emulate.
// Vertex defines: RVIZ_VERTEX_COLOUR, RVIZ_TEXTURE, RVIZ_LIGHTING, RVIZ_NORMAL (with lighting).
// Fragment defines: RVIZ_TEXTURE, RVIZ_LUMINANCE (texture stored in the red channel only).
// Without lighting the colour is the vertex colour or white, as in GL. With lighting it is
// emissive + scene ambient * ambient + light 0 diffuse * diffuse * max(N.L, 0), per vertex;
// tracking.xyz selects the vertex colour for ambient, diffuse and emissive.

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
#ifdef RVIZ_NORMAL
  IN(float3 normal, NORMAL)
#endif
#ifdef RVIZ_VERTEX_COLOUR
  IN(float4 colour, COLOR)
#endif
#ifdef RVIZ_TEXTURE
  IN(float2 uv, TEXCOORD0)
#endif
};

// Members are float4 or float4x4 so that their offsets match Ogre's packed constant list.
struct Uniforms
{
  float4x4 worldviewproj_matrix;
  float4x4 world_matrix;
  float4x4 inverse_transpose_world_matrix;
  float4x4 texture_matrix;
  float4 surface_ambient;
  float4 surface_diffuse;
  float4 surface_emissive;
  float4 ambient_light;
  float4 light_diffuse;
  float4 light_position;
  float4 point_params;
  float4 tracking;
};

struct VertexOut
{
  float4 position [[position]];
  float4 colour;
  float2 uv;
  float point_size [[point_size]];
};

struct FragmentIn
{
  float4 position [[position]];
  float4 colour;
  float2 uv;
};

vertex VertexOut fixed_function_vp(
  Vertex in [[stage_in]], constant Uniforms & u [[buffer(CONST_SLOT_START)]])
{
  VertexOut out;
  out.position = u.worldviewproj_matrix * in.position;
  out.point_size = u.point_params.x;
#ifdef RVIZ_VERTEX_COLOUR
  float4 colour = in.colour;
#else
  float4 colour = float4(1.0);
#endif
#ifdef RVIZ_LIGHTING
  float4 ambient = mix(u.surface_ambient, colour, u.tracking.x);
  float4 diffuse = mix(u.surface_diffuse, colour, u.tracking.y);
  float4 emissive = mix(u.surface_emissive, colour, u.tracking.z);
#ifdef RVIZ_NORMAL
  float3 normal = in.normal;
#else
  float3 normal = float3(0.0, 0.0, 1.0);
#endif
  normal = normalize((u.inverse_transpose_world_matrix * float4(normal, 0.0)).xyz);
  float3 world = (u.world_matrix * in.position).xyz;
  float3 to_light = normalize(u.light_position.xyz - world * u.light_position.w);
  float3 rgb = emissive.rgb + u.ambient_light.rgb * ambient.rgb +
    u.light_diffuse.rgb * diffuse.rgb * max(dot(normal, to_light), 0.0);
  colour = saturate(float4(rgb, diffuse.a));
#endif
  out.colour = colour;
#ifdef RVIZ_TEXTURE
  out.uv = (u.texture_matrix * float4(in.uv, 0.0, 1.0)).xy;
#else
  out.uv = float2(0.0);
#endif
  return out;
}

fragment float4 fixed_function_fp(
  FragmentIn in [[stage_in]]
#ifdef RVIZ_TEXTURE
  , texture2d<float> tex [[texture(0)]], sampler s [[sampler(0)]]
#endif
)
{
  float4 colour = in.colour;
#ifdef RVIZ_TEXTURE
  float4 texel = tex.sample(s, in.uv);
#ifdef RVIZ_LUMINANCE
  texel = texel.rrra;
#endif
  colour *= texel;
#endif
  return colour;
}
