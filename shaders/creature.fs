// Shade a creature part with a fixed key light, using blinn_phong() from A5.
// (Step 1: smooth shading. The toon bands come next.)
//
// Uniforms:
uniform mat4 view;
uniform vec3 base_color;
// Inputs:
in vec3 view_pos_fs_in;
in vec3 normal_fs_in;
// Outputs:
out vec3 color;
// expects: blinn_phong
void main()
{
  // key light from the upper left, slightly in front, fixed in the world
  vec3 light_world = normalize(vec3(-1.0, 1.5, 1.0));
  vec3 l = normalize(mat3(view) * light_world);
  vec3 n = normalize(normal_fs_in);
  vec3 v = normalize(-view_pos_fs_in);

  vec3 ka = base_color;
  vec3 kd = base_color;
  vec3 ks = vec3(0.3);
  float p = 50.0;
  color = blinn_phong(ka, kd, ks, p, n, v, l);
}
