// Toon-shade a creature part with a fixed key light.
//
// Same ingredients as Blinn-Phong (A5), but instead of a smooth gradient the
// diffuse term n.l is quantized into three flat bands (light, mid, dark), and
// the specular highlight becomes one hard-edged spot.
//
// Uniforms:
uniform mat4 view;
uniform vec3 base_color;
// Inputs:
in vec3 view_pos_fs_in;
in vec3 normal_fs_in;
// Outputs:
out vec3 color;

// Snap x to 0 or 1 at `edge`, with a one-pixel-wide blend so band borders
// are crisp but not jagged. fwidth(x) is how much x changes across one pixel.
float hard_step(float edge, float x)
{
  float w = max(fwidth(x), 1e-4);
  return smoothstep(edge - w, edge + w, x);
}

void main()
{
  // key light from high up on the left, fixed in the world. High enough that
  // the highlight lands on the forehead, above the eyes rather than on them.
  vec3 light_world = normalize(vec3(-1.0, 2.4, 1.0));
  vec3 l = normalize(mat3(view) * light_world);
  vec3 n = normalize(normal_fs_in);
  vec3 v = normalize(-view_pos_fs_in);

  // ---- diffuse: how much the surface faces the light, in [0,1] ----
  float diffuse = max(dot(n, l), 0.0);

  // ---- quantize into 3 bands ----
  //   diffuse > 0.55  -> light (full color)
  //   diffuse > 0.15  -> mid
  //   otherwise       -> dark (never black, so it still reads as orange)
  const float LIGHT = 1.0;
  const float MID   = 0.68;
  const float DARK  = 0.42;
  float band = mix(DARK, MID, hard_step(0.15, diffuse));
  band = mix(band, LIGHT, hard_step(0.55, diffuse));

  // ---- specular: one flat highlight where n is close to the half vector ----
  vec3 h = normalize(v + l);
  // (0.99 keeps the spot small, so it doesn't compete with the eyes)
  float spec = hard_step(0.99, max(dot(n, h), 0.0));

  color = base_color * band;
  color = mix(color, vec3(1.0, 0.96, 0.9), 0.7 * spec);
}
