#include "write_ppm.h"
#include <fstream>
#include <cassert>
#include <iostream>

bool write_ppm(
  const std::string & filename,
  const std::vector<unsigned char> & data,
  const int width,
  const int height,
  const int num_channels)
{
  assert(
    (num_channels == 3 || num_channels ==1 ) &&
    ".ppm only supports RGB or grayscale images");
  ////////////////////////////////////////////////////////////////////////////
  // Replace with your code here:
  std::ofstream out(filename);
  if (!out.is_open()) {
      return false;
  }

  out << "P3\n" << width << " " << height << "\n255\n";

  for (int i = 0; i < width*height; i++) {
      if (num_channels == 1) {
          int gray = data[i];
          out << gray << " " << gray << " " << gray << "\n";
      }
      else {
          int r = data[3*i];
          int g = data[3*i+1];
          int b = data[3*i+2];
          out << r << " " << g << " " << b << "\n";
      }
  }
  out.close();
  return true;
  ////////////////////////////////////////////////////////////////////////////
}
