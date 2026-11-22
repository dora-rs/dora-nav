#include "occupancy_grid.h"

#include <cctype>
#include <fstream>
#include <sstream>

namespace nav_costmap {

namespace {
std::string trim(const std::string& s) {
  size_t a = 0, b = s.size();
  while (a < b && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
  while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
  return s.substr(a, b - a);
}
// Next whitespace-separated token of a pgm header, skipping '#' comments.
bool pgmToken(std::istream& in, std::string& tok) {
  tok.clear();
  int c;
  while ((c = in.get()) != EOF) {
    if (c == '#') { while ((c = in.get()) != EOF && c != '\n') {} continue; }
    if (std::isspace(c)) { if (!tok.empty()) return true; continue; }
    tok.push_back(static_cast<char>(c));
  }
  return !tok.empty();
}
}  // namespace

bool loadMapYaml(const std::string& yaml_path, OccupancyGrid& out, std::string& err) {
  std::ifstream y(yaml_path);
  if (!y) { err = "cannot open " + yaml_path; return false; }
  std::string image, line;
  double res = 0.05, ox = 0, oy = 0, occ_th = 0.65, free_th = 0.196;
  bool negate = false;
  while (std::getline(y, line)) {
    const auto c = line.find(':');
    if (c == std::string::npos) continue;
    const std::string k = trim(line.substr(0, c)), v = trim(line.substr(c + 1));
    try {
      if (k == "image") image = v;
      else if (k == "resolution") res = std::stod(v);
      else if (k == "negate") negate = std::stoi(v) != 0;
      else if (k == "occupied_thresh") occ_th = std::stod(v);
      else if (k == "free_thresh") free_th = std::stod(v);
      else if (k == "origin") {
        std::string s = v;
        for (char& ch : s) if (ch == '[' || ch == ']' || ch == ',') ch = ' ';
        std::istringstream os(s);
        if (!(os >> ox >> oy)) { err = "bad origin in " + yaml_path; return false; }
      }
    } catch (const std::exception&) { err = "bad value for '" + k + "' in " + yaml_path; return false; }
  }
  if (image.empty()) { err = "no image in " + yaml_path; return false; }
  if (image.front() != '/') {
    const auto slash = yaml_path.find_last_of('/');
    image = (slash == std::string::npos ? std::string() : yaml_path.substr(0, slash + 1)) + image;
  }
  std::ifstream p(image, std::ios::binary);
  if (!p) { err = "cannot open " + image; return false; }
  std::string magic, ws, hs, ms;
  if (!pgmToken(p, magic) || magic != "P5" || !pgmToken(p, ws) || !pgmToken(p, hs) || !pgmToken(p, ms)) {
    err = image + ": not a binary (P5) pgm"; return false;
  }
  const int w = std::stoi(ws), h = std::stoi(hs), maxval = std::stoi(ms);
  if (w <= 0 || h <= 0 || maxval != 255) { err = image + ": unsupported size or maxval"; return false; }
  std::vector<unsigned char> px(static_cast<size_t>(w) * h);
  if (!p.read(reinterpret_cast<char*>(px.data()), static_cast<std::streamsize>(px.size()))) {
    err = image + ": truncated"; return false;
  }
  out.resolution = res; out.origin_x = ox; out.origin_y = oy; out.width = w; out.height = h;
  out.data.assign(px.size(), -1);
  for (int r = 0; r < h; ++r)
    for (int c = 0; c < w; ++c) {
      const double v = px[static_cast<size_t>(r) * w + c];
      const double prob = negate ? v / 255.0 : (255.0 - v) / 255.0;
      out.at(c, h - 1 - r) = prob > occ_th ? 100 : prob < free_th ? 0 : -1;
    }
  return true;
}

}  // namespace nav_costmap
