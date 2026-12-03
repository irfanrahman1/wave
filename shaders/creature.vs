// Transform a creature vertex into view space and clip space.
//
// Uniforms:
uniform mat4 proj;   // perspective projection
uniform mat4 view;   // world -> camera
uniform mat4 model;  // object -> world (one body part)
// Inputs:
layout(location = 0) in vec3 pos_vs_in;
layout(location = 1) in vec3 normal_vs_in;
// Outputs:
out vec3 view_pos_fs_in;   // position in camera space
out vec3 normal_fs_in;     // normal in camera space
void main()
{
  mat4 MV = view * model;
  vec4 p = MV * vec4(pos_vs_in, 1.0);
  view_pos_fs_in = p.xyz;
  // inverse-transpose keeps normals perpendicular under non-uniform scale,
  // which matters once body parts are stretched into ellipsoids
  normal_fs_in = mat3(transpose(inverse(MV))) * normal_vs_in;
  gl_Position = proj * p;
}
