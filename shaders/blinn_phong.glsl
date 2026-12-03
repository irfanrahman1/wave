// Compute Blinn-Phong Shading given a material specification, a point on a
// surface and a light direction. Assume the light is white and has a low
// ambient intensity.
//
// Inputs:
//   ka  rgb ambient color
//   kd  rgb diffuse color
//   ks  rgb specular color
//   p  specular exponent (shininess)
//   n  unit surface normal direction
//   v  unit direction from point on object to eye
//   l  unit light direction
// Returns rgb color
vec3 blinn_phong(
  vec3 ka,
  vec3 kd,
  vec3 ks,
  float p,
  vec3 n,
  vec3 v,
  vec3 l)
{
  /////////////////////////////////////////////////////////////////////////////
  // Replace with your code 
  vec3 ambient = 0.1 * ka;

  float n_dot_l = dot(n, l);
  if(n_dot_l < 0.0) {
      n_dot_l = 0.0;
  }
  vec3 diffuse = kd * n_dot_l;

  vec3 v_plus_l = v + l;
  float n_dot_h = 0.0;
  if(length(v_plus_l) > 0.0) {
      vec3 h = normalize(v_plus_l);
      n_dot_h = dot(n, h);
  }
  if(n_dot_h < 0.0) {
      n_dot_h = 0.0;
  }
  vec3 specular = ks * pow(n_dot_h, p);

  return ambient + diffuse + specular;
  /////////////////////////////////////////////////////////////////////////////
}


