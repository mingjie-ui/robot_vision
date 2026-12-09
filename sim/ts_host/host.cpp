/*
 * host.cpp —— 把 ts_port.cpp **原样**编到 PC 上，和 Python 的 three_stage.py 对表
 *
 * 为什么这么做：板上跑一遍要 40 秒（编译+烧录），而"同一张图 C++ 和 Python 差多少"
 * 要试几十张。所以把同一份 .cpp 用 MSVC 编成 host 程序，喂 sim\pose_lib 的
 * .raw（PNG 由 run_align.py 转成裸 RGB888）逐张对比；确认一致之后再上板复验一遍。
 *
 * 用法（由 sim\ts_host\run_align.py 调用，不手敲）：
 *   host.exe manifest.txt
 *   manifest 每行: <raw_path>\t<name>
 * 输出（每张一行，字段顺序固定，供 run_align.py 解析）：
 *   TS <name> stage=.. phi=.. x=.. y=.. h750=.. h1500=.. v750=.. tilt750=.. tilt1500=..
 *      uc=.. note=.. det_us=.. solve_us=..
 */
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "../../esp32/zone2_nav/ts_port.cpp"

static void printNum(const char *tag, bool has, float v) {
  if (has) printf("%s=%.4f ", tag, v);
  else     printf("%s=nan ", tag);
}

int main(int argc, char **argv) {
  if (argc < 2) {
    fprintf(stderr, "usage: host <manifest>\n");
    return 2;
  }
  FILE *mf = fopen(argv[1], "rb");
  if (!mf) { fprintf(stderr, "cannot open manifest\n"); return 2; }

  TsParams p;
  tsParamsDefault(&p);
  const float pitch_fixed = TS_PITCH_FIX_DEF;

  std::vector<uint8_t> img((size_t)320 * 240 * 3);
  std::vector<uint8_t> work((size_t)320 * 240);
  float colbuf[TS_MAX_W], rowbuf[TS_MAX_H];

  char line[1024];
  while (fgets(line, sizeof(line), mf)) {
    char *tab = strchr(line, '\t');
    if (!tab) continue;
    *tab = 0;
    const char *path = line;
    std::string name = tab + 1;
    while (!name.empty() && (name.back() == '\n' || name.back() == '\r')) name.pop_back();

    FILE *f = fopen(path, "rb");
    if (!f) { printf("TS %s stage=ERR\n", name.c_str()); continue; }
    const size_t got = fread(img.data(), 1, img.size(), f);
    fclose(f);
    if (got != img.size()) { printf("TS %s stage=SHORT got=%zu\n", name.c_str(), got); continue; }

    TsDet det;
    const auto t0 = std::chrono::steady_clock::now();
    tsDetect(img.data(), 320, 240, &p, &det, work.data(), colbuf, rowbuf);
    const auto t1 = std::chrono::steady_clock::now();
    TsPose pose;
    tsSolve(&det, &p, pitch_fixed, 0.0f, &pose);
    const auto t2 = std::chrono::steady_clock::now();

    printf("TS %s stage=%s ", name.c_str(), pose.stage);
    printNum("phi", pose.has_phi, pose.phi);
    printNum("x", pose.has_x, pose.x);
    printNum("y", pose.has_y, pose.y);
    printNum("h750", det.h750.ok, det.h750.pos);
    printNum("h1500", det.h1500.ok, det.h1500.pos);
    printNum("v750", det.v750.ok, det.v750.pos);
    printNum("tilt750", det.h750.ok, det.h750.tilt);
    printNum("tilt1500", det.h1500.ok, det.h1500.tilt);
    printNum("uc", det.has_band, det.band_uc);
    printf("note=%s det_us=%lld solve_us=%lld\n", det.note,
           (long long)std::chrono::duration_cast<std::chrono::microseconds>(t1 - t0).count(),
           (long long)std::chrono::duration_cast<std::chrono::microseconds>(t2 - t1).count());
  }
  fclose(mf);
  return 0;
}
