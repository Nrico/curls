// Desktop harness: runs the exact engine used on the ESP32 and dumps frames as PPM (for visual tests).
// usage: host script.txt   commands: expr N | action N | step N | shot file.ppm | closeup 0/1 | auto 0/1 | micro N | blink 0/1 | mic 0/1 | talk 0/1
// build with -DPUP_STATS to print triangle / fragment counts per shot (used for the performance estimate)
#include "../lib/puppet/puppet.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <chrono>
#ifdef PUP_STATS
namespace pup { extern unsigned long g_stat_tris, g_stat_frags; }
#endif
static uint16_t fb[128 * 128];
static void save(const char* path) {
  FILE* f = fopen(path, "wb"); fprintf(f, "P6\n128 128\n255\n");
  for (int i = 0; i < 128 * 128; i++) {
    uint16_t p = fb[i];
    unsigned char c[3] = {(unsigned char)(((p >> 11) & 31) * 255 / 31), (unsigned char)(((p >> 5) & 63) * 255 / 63), (unsigned char)((p & 31) * 255 / 31)};
    fwrite(c, 1, 3, f);
  }
  fclose(f);
}
static void shot(const char* path, double& ms, int& n) {
#ifdef PUP_STATS
  pup::g_stat_tris = pup::g_stat_frags = 0;
#endif
  auto t0 = std::chrono::steady_clock::now();
  pup::render(fb);
  ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count(); n++;
#ifdef PUP_STATS
  fprintf(stderr, "  %-22s tris %5lu  fragments %6lu\n", path, pup::g_stat_tris, pup::g_stat_frags);
#endif
  save(path);
}
int main(int argc, char** argv) {
  pup::init(7); pup::setAuto(false); pup::setMicroAuto(false);
  FILE* in = argc > 1 ? fopen(argv[1], "r") : stdin; char line[256];
  double renderMs = 0; int renders = 0;
  while (fgets(line, sizeof(line), in)) {
    char cmd[32], arg[200] = ""; if (sscanf(line, "%31s %199s", cmd, arg) < 1) continue;
    if (!strcmp(cmd, "expr")) pup::setExpr(atoi(arg));
    else if (!strcmp(cmd, "action")) pup::play(atoi(arg));
    else if (!strcmp(cmd, "closeup")) pup::setCloseup(atoi(arg));
    else if (!strcmp(cmd, "camera")) pup::setCameraShot(atoi(arg));
    else if (!strcmp(cmd, "smart")) pup::setCameraAuto(atoi(arg));
    else if (!strcmp(cmd, "auto")) pup::setAuto(atoi(arg));
    else if (!strcmp(cmd, "mic")) pup::setMicroAuto(atoi(arg));
    else if (!strcmp(cmd, "micro")) pup::micro(atoi(arg));
    else if (!strcmp(cmd, "blink")) pup::setBlink(atoi(arg));
    else if (!strcmp(cmd, "talk")) pup::setTalking(atoi(arg));
    else if (!strcmp(cmd, "step")) { int n = atoi(arg); for (int i = 0; i < n; i++) pup::update(1.f / 30.f); }
    else if (!strcmp(cmd, "shot")) shot(arg, renderMs, renders);
  }
  if (renders) fprintf(stderr, "avg host render %.3f ms over %d frames\n", renderMs / renders, renders);
  return 0;
}
