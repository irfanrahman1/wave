// Wave: a toon-shaded creature built from spheres.
//
// A body, four limbs and a face, each a stretched A6 sphere, posed over time
// with A7 forward kinematics and Catmull-Rom keyframes, and toon-shaded (A5).
//
// Usage:
//   ./wave                    play the animation live (drag to orbit, scroll to zoom)
//   ./wave --snapshot out.ppm render one frame, save it with A1 write_ppm, quit
//   ./wave --time 0.5 ...     pose the creature at t = 0.5 seconds (with --snapshot)
//   ./wave --video out.mp4    render the whole animation in one run and pipe the
//                             frames straight into ffmpeg (needs ffmpeg installed)
//   ./wave --video out.mp4 --fps 30   frames per second (default 30)
//
// Shaders hot-reload when you save them, like in the shader-pipeline assignment.

#include "gl.h"
#include <GLFW/glfw3.h>

#include "create_shader_program_from_files.h"
#include "creature.h"
#include "last_modification_time.h"
#include "print_opengl_info.h"
#include "report_gl_error.h"
#include "sphere_mesh.h"
#include "write_ppm.h"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

#ifndef SHADER_DIR
#  define SHADER_DIR "shaders"
#endif

// Window size in screen points (a Retina framebuffer is 2x this)
int width = 960;
int height = 540;
bool mouse_down = false;

Eigen::Affine3f view =
  // camera 6 units back, aimed slightly above the body's center, so both the
  // feet on the ground and the top of a hop stay in frame
  Eigen::Affine3f::Identity() * Eigen::Translation3f(0, -0.15f, -6);
Eigen::Matrix4f proj = Eigen::Matrix4f::Identity();

// GPU copy of one mesh
struct GpuMesh
{
  GLuint vao = 0, vbo_pos = 0, vbo_normal = 0, ebo = 0;
  GLsizei num_indices = 0;
};

// Upload positions (location 0), normals (location 1) and triangles
GpuMesh upload_mesh(
  const Eigen::MatrixXd & V,
  const Eigen::MatrixXi & F,
  const Eigen::MatrixXd & N)
{
  // OpenGL wants tightly packed rows of floats
  const Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor> Vf = V.cast<float>();
  const Eigen::Matrix<float, Eigen::Dynamic, 3, Eigen::RowMajor> Nf = N.cast<float>();
  const Eigen::Matrix<GLuint, Eigen::Dynamic, 3, Eigen::RowMajor> Fu = F.cast<GLuint>();

  GpuMesh m;
  m.num_indices = Fu.size();
  glGenVertexArrays(1, &m.vao);
  glBindVertexArray(m.vao);

  glGenBuffers(1, &m.vbo_pos);
  glBindBuffer(GL_ARRAY_BUFFER, m.vbo_pos);
  glBufferData(GL_ARRAY_BUFFER, sizeof(float) * Vf.size(), Vf.data(), GL_STATIC_DRAW);
  glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void*)0);
  glEnableVertexAttribArray(0);

  glGenBuffers(1, &m.vbo_normal);
  glBindBuffer(GL_ARRAY_BUFFER, m.vbo_normal);
  glBufferData(GL_ARRAY_BUFFER, sizeof(float) * Nf.size(), Nf.data(), GL_STATIC_DRAW);
  glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void*)0);
  glEnableVertexAttribArray(1);

  glGenBuffers(1, &m.ebo);
  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, m.ebo);
  glBufferData(GL_ELEMENT_ARRAY_BUFFER, sizeof(GLuint) * Fu.size(), Fu.data(), GL_STATIC_DRAW);

  glBindVertexArray(0);
  return m;
}

// Perspective projection with a 35 degree vertical field of view
void update_projection(int w, int h)
{
  const float near_val = 0.01f, far_val = 100.0f;
  const float top = std::tan(35.0 / 360.0 * M_PI) * near_val;
  const float right = top * float(w) / float(h);
  proj.setZero();
  proj(0,0) = near_val / right;
  proj(1,1) = near_val / top;
  proj(2,2) = -(far_val + near_val) / (far_val - near_val);
  proj(2,3) = -(2.0f * far_val * near_val) / (far_val - near_val);
  proj(3,2) = -1.0f;
}

// Read the framebuffer and save it with A1's write_ppm (rows flipped,
// since OpenGL's first row is the bottom of the image)
bool save_frame(const std::string & path, int fb_w, int fb_h)
{
  std::vector<unsigned char> bottom_up(3 * fb_w * fb_h), top_down(3 * fb_w * fb_h);
  glPixelStorei(GL_PACK_ALIGNMENT, 1);
  glReadPixels(0, 0, fb_w, fb_h, GL_RGB, GL_UNSIGNED_BYTE, bottom_up.data());
  for(int y = 0; y < fb_h; y++)
  {
    std::copy(
      bottom_up.begin() + 3 * fb_w * (fb_h - 1 - y),
      bottom_up.begin() + 3 * fb_w * (fb_h - y),
      top_down.begin() + 3 * fb_w * y);
  }
  return write_ppm(path, top_down, fb_w, fb_h, 3);
}

int main(int argc, char * argv[])
{
  std::string snapshot_path;
  double fixed_time = -1.0;  // < 0 means "use the clock"
  std::string video_path;
  int fps = 30;
  for(int i = 1; i < argc; i++)
  {
    if(std::string(argv[i]) == "--snapshot" && i + 1 < argc)
    {
      snapshot_path = argv[++i];
    }else if(std::string(argv[i]) == "--time" && i + 1 < argc)
    {
      fixed_time = std::atof(argv[++i]);
    }else if(std::string(argv[i]) == "--video" && i + 1 < argc)
    {
      video_path = argv[++i];
    }else if(std::string(argv[i]) == "--fps" && i + 1 < argc)
    {
      fps = std::max(1, std::atoi(argv[++i]));
    }
  }

  // ---- Skeleton (A7): rest pose; joint angles are set every frame ----
  Skeleton skeleton = make_creature_skeleton();

  if(!glfwInit())
  {
    std::cerr << "Could not initialize glfw" << std::endl;
    return EXIT_FAILURE;
  }
  glfwSetErrorCallback([](int, const char * d){ std::cerr << d << std::endl; });
  glfwWindowHint(GLFW_SAMPLES, 4);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 1);
  glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
  glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);
  GLFWwindow * window = glfwCreateWindow(width, height, "Wave", NULL, NULL);
  if(!window)
  {
    glfwTerminate();
    std::cerr << "Could not create glfw window" << std::endl;
    return EXIT_FAILURE;
  }
  glfwMakeContextCurrent(window);
  if(!gladLoadGLLoader((GLADloadproc) glfwGetProcAddress))
  {
    std::cerr << "Failed to load OpenGL" << std::endl;
    return EXIT_FAILURE;
  }
  print_opengl_info(window);

  // ---- Mesh: one A6 sphere with A6 per-vertex normals ----
  Eigen::MatrixXd V, N;
  Eigen::MatrixXi F;
  sphere_mesh(96, 48, V, F, N);
  std::cout << "sphere: " << V.rows() << " vertices, " << F.rows() << " triangles" << std::endl;
  const GpuMesh sphere_gpu = upload_mesh(V, F, N);
  igl::opengl::report_gl_error("upload_mesh");

  // ---- Shaders (A5 blinn_phong + our creature shaders) ----
  const std::string dir = SHADER_DIR;
  const std::vector<std::string> vs_paths = {dir + "/version410.glsl", dir + "/creature.vs"};
  const std::vector<std::string> fs_paths = {
    dir + "/version410.glsl", dir + "/blinn_phong.glsl", dir + "/creature.fs"};
  GLuint prog_id = 0;
  double last_compile = 0;

  // ---- Input: drag to orbit, scroll to zoom, Esc to quit ----
  glfwSetKeyCallback(window, [](GLFWwindow * w, int key, int, int, int)
  {
    if(key == GLFW_KEY_ESCAPE) glfwSetWindowShouldClose(w, true);
  });
  glfwSetMouseButtonCallback(window, [](GLFWwindow *, int, int action, int)
  {
    mouse_down = action == GLFW_PRESS;
  });
  glfwSetCursorPosCallback(window, [](GLFWwindow *, double x, double y)
  {
    static double last_x = x, last_y = y;
    if(mouse_down)
    {
      const float factor = std::abs(view.matrix()(2,3));
      view.rotate(Eigen::AngleAxisf((x - last_x) * factor / width, Eigen::Vector3f(0,1,0)));
      view.rotate(Eigen::AngleAxisf((y - last_y) * factor / height,
        view.matrix().topLeftCorner<3,3>().inverse() * Eigen::Vector3f(1,0,0)));
    }
    last_x = x; last_y = y;
  });
  glfwSetScrollCallback(window, [](GLFWwindow *, double, double dy)
  {
    view.matrix()(2,3) = std::min(std::max(view.matrix()(2,3) + (float)dy, -50.0f), -2.0f);
  });

  glEnable(GL_DEPTH_TEST);
  glEnable(GL_CULL_FACE);

  // ---- Video mode: one run, every frame piped into ffmpeg ----
  // No image files: each frame's pixels go straight from the GPU to ffmpeg,
  // which flips them right side up, scales to 960x540 and encodes the mp4.
  const int WARMUP = 5;  // frames drawn first so macOS has shown the window
  const int video_frames = (int)std::lround(ANIMATION_LENGTH * fps);
  FILE * ffmpeg = nullptr;
  std::vector<unsigned char> pixels;
  if(!video_path.empty())
  {
    glfwSwapInterval(0);  // don't wait for the screen refresh between frames
    std::cout << "rendering " << video_frames << " frames (" << ANIMATION_LENGTH
      << " s at " << fps << " fps) to " << video_path << std::endl;
  }

  int frames_drawn = 0;
  while(!glfwWindowShouldClose(window))
  {
    // Recompile whenever a shader file is saved
    bool changed = false;
    for(const auto & p : vs_paths) changed |= last_modification_time(p) > last_compile;
    for(const auto & p : fs_paths) changed |= last_modification_time(p) > last_compile;
    if(changed)
    {
      // remember the newest file time we compiled, so we only rebuild on a new save
      last_compile = 0;
      for(const auto & p : vs_paths) last_compile = std::max(last_compile, last_modification_time(p));
      for(const auto & p : fs_paths) last_compile = std::max(last_compile, last_modification_time(p));
      if(prog_id) glDeleteProgram(prog_id);
      if(!create_shader_program_from_files(vs_paths, {}, {}, fs_paths, prog_id))
      {
        glDeleteProgram(prog_id);
        prog_id = 0;
      }
    }

    int fb_w, fb_h;
    glfwGetFramebufferSize(window, &fb_w, &fb_h);
    glViewport(0, 0, fb_w, fb_h);
    update_projection(fb_w, fb_h);

    glClearColor(0.93f, 0.94f, 0.97f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    glUseProgram(prog_id);
    glUniformMatrix4fv(glGetUniformLocation(prog_id, "proj"), 1, GL_FALSE, proj.data());
    glUniformMatrix4fv(glGetUniformLocation(prog_id, "view"), 1, GL_FALSE, view.matrix().data());

    // Pose the skeleton for this moment: xzx Euler angles (degrees) per bone
    const int video_frame = frames_drawn - WARMUP;  // < 0 while warming up
    const double t =
      !video_path.empty() ? std::max(video_frame, 0) / double(fps) :
      fixed_time >= 0 ? fixed_time : glfwGetTime();
    const CreaturePose pose = creature_pose(t);
    for(int b = 0; b < NUM_BONES; b++) skeleton[b].xzx = pose.xzx[b];

    // Every part is the same sphere mesh with its own model matrix and color
    glBindVertexArray(sphere_gpu.vao);
    for(const Part & part : creature_parts(skeleton, pose))
    {
      glUniformMatrix4fv(glGetUniformLocation(prog_id, "model"), 1, GL_FALSE, part.model.data());
      glUniform3fv(glGetUniformLocation(prog_id, "base_color"), 1, part.color.data());
      glDrawElements(GL_TRIANGLES, sphere_gpu.num_indices, GL_UNSIGNED_INT, 0);
    }
    glBindVertexArray(0);

    // Video mode: read this frame back and hand it to ffmpeg
    if(!video_path.empty() && video_frame >= 0)
    {
      if(!ffmpeg)
      {
        const std::string cmd =
          "ffmpeg -y -loglevel error -f rawvideo -pix_fmt rgb24 -s " +
          std::to_string(fb_w) + "x" + std::to_string(fb_h) +
          " -framerate " + std::to_string(fps) + " -i - " +
          "-vf vflip,scale=960:540:flags=lanczos -pix_fmt yuv420p -crf 18 '" +
          video_path + "'";
        ffmpeg = popen(cmd.c_str(), "w");
        if(!ffmpeg)
        {
          std::cerr << "could not start ffmpeg (brew install ffmpeg)" << std::endl;
          break;
        }
        pixels.resize(3 * fb_w * fb_h);
      }
      glPixelStorei(GL_PACK_ALIGNMENT, 1);
      glReadPixels(0, 0, fb_w, fb_h, GL_RGB, GL_UNSIGNED_BYTE, pixels.data());
      fwrite(pixels.data(), 1, pixels.size(), ffmpeg);
      if((video_frame + 1) % fps == 0 || video_frame + 1 == video_frames)
      {
        std::cout << "\r" << (video_frame + 1) << " / " << video_frames << " frames" << std::flush;
      }
      if(video_frame + 1 == video_frames)
      {
        const int status = pclose(ffmpeg);
        ffmpeg = nullptr;
        std::cout << std::endl << (status == 0 ? "saved " : "ffmpeg failed: ") << video_path << std::endl;
        break;
      }
    }
    frames_drawn++;

    // A few warm-up frames so macOS has actually shown the window
    if(!snapshot_path.empty() && frames_drawn == WARMUP)
    {
      glFinish();
      if(save_frame(snapshot_path, fb_w, fb_h))
        std::cout << "saved " << snapshot_path << " (" << fb_w << "x" << fb_h << ")" << std::endl;
      else
        std::cerr << "could not write " << snapshot_path << std::endl;
      break;
    }

    glfwSwapBuffers(window);
    glfwPollEvents();
  }

  if(ffmpeg) pclose(ffmpeg);  // window closed early: finish what we have
  glfwDestroyWindow(window);
  glfwTerminate();
  return EXIT_SUCCESS;
}
