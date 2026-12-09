/*
 * sd_early.ino —— 诊断：为什么 zone2_nav 里 SD_MMC.begin() 挂不上，而 sd_probe2 能挂上
 *
 * 三个对照实验（**全程不格式化卡**，只读）：
 *   ① 什么都不设，直接 SD_MMC.begin("/sdcard", true)
 *      —— 这是"最早时刻、没有摄像头/模型/arena 占过内存"的裸板条件。
 *         如果这一步就失败，那"初始化时机太靠后 / DMA 内存碎片"这个假设直接被否掉。
 *   ② 先 setPins(CLK=39, CMD=38, D0=40) 再 begin（和 sd_probe2 完全一样的做法）
 *   ③ 故意把 zone2_nav 的内存占用复现出来（2.9 MB 模型缓冲 + 0.5 MB arena
 *      + 230 KB RGB，全在 PSRAM），再 end()/setPins()/begin() 一次
 *      —— 如果②成功、③也成功，"碎片化害得 SD 挂不上"这条彻底排除。
 *
 * 结论判读：
 *   ① 失败 + ② 成功  → 根因是 **没有 setPins**（generic esp32s3 变体没有
 *                       BOARD_HAS_SDMMC，SD_MMC 的 _pin_* 初值全是 -1，
 *                       begin() 在 SD_MMC.cpp:192 就 return false，没碰硬件）
 *   ① 成功           → 那 zone2_nav 的失败另有原因（内存/时机），继续查
 *   ② 也失败         → 卡不在位 / 卡不是 FAT32 / 接线松 → 需要人动手
 */

#include "SD_MMC.h"
#include "FS.h"
#include "esp_heap_caps.h"
// 低层探测：用来区分"卡根本没应答"和"卡在、只是 FAT 读不出来"（**不格式化卡**）
#include "driver/sdmmc_host.h"
#include "sdmmc_cmd.h"

#define SD_PIN_CLK 39
#define SD_PIN_CMD 38
#define SD_PIN_D0  40

// 低层探测：绕过 FAT，直接问卡"你在不在、你能不能说身份"
//   结论判读（esp_err_t）：
//     ESP_OK(0)              → **卡在、引脚对**，问题只在 FAT（exFAT/未格式化）
//     ESP_ERR_TIMEOUT(0x107) → 卡没应答：没插卡 / 接触不良 / 供电
//     其它                   → 见 IDF sdmmc 错误码
//   ★ 全程只做 CMD0/CMD8/ACMD41/CMD2/CMD3/CMD9 这类识别命令，**不写卡、不格式化**。
static void cardProbe() {
  SD_MMC.end();
  delay(100);
  sdmmc_host_deinit();          // 前面的 begin() 可能已经 init 过 host，先收干净
  delay(50);

  sdmmc_host_t host = SDMMC_HOST_DEFAULT();
  host.flags = SDMMC_HOST_FLAG_1BIT;
  host.slot = SDMMC_HOST_SLOT_1;
  host.max_freq_khz = 400;      // 先低速识别，最稳

  sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
  slot.clk = (gpio_num_t)SD_PIN_CLK;
  slot.cmd = (gpio_num_t)SD_PIN_CMD;
  slot.d0  = (gpio_num_t)SD_PIN_D0;
  slot.width = 1;

  esp_err_t e1 = sdmmc_host_init();
  esp_err_t e2 = (e1 == ESP_OK) ? sdmmc_host_init_slot(SDMMC_HOST_SLOT_1, &slot) : e1;
  static sdmmc_card_t card;
  memset(&card, 0, sizeof(card));
  esp_err_t e3 = (e2 == ESP_OK) ? sdmmc_card_init(&host, &card) : e2;

  Serial.printf("  [probe] host_init=%d slot_init=%d card_init=%d(0x%X)", (int)e1, (int)e2,
                (int)e3, (unsigned)e3);
  if (e3 == ESP_OK) {
    Serial.printf("  → 卡有应答：%s  %llu MB（引脚对，问题只在 FAT）\n",
                  (const char *)card.cid.name,
                  (unsigned long long)((uint64_t)card.csd.capacity * card.csd.sector_size /
                                       (1024ULL * 1024ULL)));
  } else if (e3 == ESP_ERR_TIMEOUT) {
    Serial.println("  → ESP_ERR_TIMEOUT：卡没应答（没插卡/接触不良/供电）");
  } else {
    Serial.println("  → 其它错误，见 IDF sdmmc 错误码");
  }
  sdmmc_host_deinit();
}

static const char *typeName(sdcard_type_t t) {
  switch (t) {
    case CARD_NONE: return "NONE";
    case CARD_MMC:  return "MMC";
    case CARD_SD:   return "SDSC";
    case CARD_SDHC: return "SDHC";
    default:        return "UNKNOWN";
  }
}

static void memDump(const char *tag) {
  Serial.printf("[mem] %-10s heap=%u  internal_free=%u KB largest=%u KB  psram_free=%u KB\n",
                tag,
                (unsigned)esp_get_free_heap_size(),
                (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) / 1024),
                (unsigned)(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) / 1024),
                (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024));
}

// 打印挂载结果；成功返回 true
static bool report(const char *tag, bool beginRet, uint32_t ms) {
  sdcard_type_t t = SD_MMC.cardType();
  Serial.printf("  [%s] begin=%s (%u ms)  cardType=%s  size=%llu MB\n",
                tag, beginRet ? "true" : "false", (unsigned)ms, typeName(t),
                SD_MMC.cardSize() / (1024ULL * 1024ULL));
  return beginRet && t != CARD_NONE;
}

// 读一份 2.9 MB 文件测带宽（只读，不写卡）
static void readSpeedTest() {
  File f = SD_MMC.open("/zone2/model.tflite", FILE_READ);
  if (!f) { Serial.println("  [read] /zone2/model.tflite 不存在（还没 push 过模型）"); return; }
  const size_t n = (size_t)f.size();
  uint8_t *buf = (uint8_t *)heap_caps_malloc(n, MALLOC_CAP_SPIRAM);
  if (!buf) { Serial.printf("  [read] PSRAM 申请 %u B 失败\n", (unsigned)n); f.close(); return; }
  uint32_t t0 = millis();
  size_t got = 0;
  while (got < n) {                       // 循环读，容忍短读
    size_t r = f.read(buf + got, n - got);
    if (r == 0) break;
    got += r;
  }
  uint32_t ms = millis() - t0;
  f.close();
  Serial.printf("  [read] %u/%u B  %u ms  %.2f MB/s  前 8 字节=%02X %02X %02X %02X %02X %02X %02X %02X\n",
                (unsigned)got, (unsigned)n, (unsigned)ms,
                ms ? (float)got / 1048576.0f * 1000.0f / (float)ms : 0.0f,
                buf[0], buf[1], buf[2], buf[3], buf[4], buf[5], buf[6], buf[7]);
  heap_caps_free(buf);
}

static void runAll();   // 三组实验；串口敲 x 可重跑（不然启动那几行没人在听就丢了）

void setup() {
  delay(1500);
  Serial.begin(115200);
  delay(300);
  runAll();
}

// 板子上没有"重启命令"，又不方便为了抓 3 行日志反复烧录：
// 敲 x 重跑一遍实验，这样随便什么时候连上都能拿到完整输出。
// ⚠ 但 ① 必须在新启动后第一次跑才有效：setPins() 会把引脚**永久写进 SD_MMC 对象**，
//   重跑时 ① 就不是"从没 setPins"的状态了（实测踩过：重跑时 ① 也能挂上）。
//   所以另给了 `r` = ESP.restart()：连上串口 → 发 r → 抓到的就是一轮干净的启动日志。
void loop() {
  static uint32_t last = 0;
  if (millis() - last > 3000) {
    last = millis();
    Serial.printf("[hb] 在线，敲 x 重跑三组实验 / 敲 r 重启后抓干净的一轮（uptime=%lus）\n",
                  (unsigned long)(millis() / 1000));
  }
  if (Serial.available()) {
    int c = Serial.read();
    if (c == 'x' || c == 'X') runAll();
    if (c == 'r' || c == 'R') {
      Serial.println("[ctl] 重启，抓干净的一轮 ...");
      Serial.flush();
      delay(150);
      ESP.restart();
    }
  }
  delay(10);
}

static void runAll() {
  Serial.println("\n=== sd_early：SD_MMC 挂载根因诊断（不格式化卡）===");
  memDump("boot");

  // ---------- ① 不 setPins，直接 begin（最早时刻、裸板） ----------
  Serial.println("\n--- ① begin() 不 setPins（最早时刻，无任何额外内存占用）---");
  SD_MMC.end();
  delay(150);
  {
    uint32_t t0 = millis();
    bool ok = SD_MMC.begin("/sdcard", true);
    report("no-setPins", ok, millis() - t0);
    if (ok) { readSpeedTest(); SD_MMC.end(); delay(150); }
  }

  // ---------- ② setPins(39/38/40) 再 begin（sd_probe2 的做法） ----------
  Serial.println("\n--- ② setPins(39/38/40) 后 begin() ---");
  SD_MMC.end();
  delay(150);
  bool pinsOk = SD_MMC.setPins(SD_PIN_CLK, SD_PIN_CMD, SD_PIN_D0);
  Serial.printf("  setPins(clk=%d cmd=%d d0=%d) -> %s\n",
                SD_PIN_CLK, SD_PIN_CMD, SD_PIN_D0, pinsOk ? "true" : "false");
  bool ok2 = false;
  if (pinsOk) {
    uint32_t t0 = millis();
    ok2 = SD_MMC.begin("/sdcard", true);
    if (report("setPins", ok2, millis() - t0)) readSpeedTest();
  }

  // ---------- ③ 复现 zone2_nav 的内存占用，再挂一次 ----------
  Serial.println("\n--- ③ 先吃掉 2.9MB+0.5MB+230KB PSRAM（模拟 zone2_nav），再挂一次 ---");
  Serial.printf("  (② 的结果 = %s)\n", ok2 ? "成功" : "失败");
  uint8_t *model = (uint8_t *)heap_caps_aligned_alloc(16, 2897904, MALLOC_CAP_SPIRAM);
  uint8_t *arena = (uint8_t *)heap_caps_aligned_alloc(16, 524288, MALLOC_CAP_SPIRAM);
  uint8_t *rgb   = (uint8_t *)heap_caps_malloc(230400, MALLOC_CAP_SPIRAM);
  Serial.printf("  申请结果 model=%p arena=%p rgb=%p\n", model, arena, rgb);
  if (model) memset(model, 0xA5, 2897904);       // 真的写一遍，把页表/映射落实
  if (arena) memset(arena, 0x5A, 524288);
  if (rgb)   memset(rgb, 0x11, 230400);
  memDump("pressure");

  SD_MMC.end();
  delay(150);
  bool pinsOk3 = SD_MMC.setPins(SD_PIN_CLK, SD_PIN_CMD, SD_PIN_D0);
  Serial.printf("  setPins 再设一次 -> %s\n", pinsOk3 ? "true" : "false");
  if (pinsOk3) {
    uint32_t t0 = millis();
    bool ok3 = SD_MMC.begin("/sdcard", true);
    if (report("pressure", ok3, millis() - t0)) readSpeedTest();
  }

  // 释放压力缓冲，打印恢复后的内存
  if (model) heap_caps_free(model);
  if (arena) heap_caps_free(arena);
  if (rgb)   heap_caps_free(rgb);
  memDump("released");

  // ---------- ④ 低层探测：卡到底在不在（区分"没卡" vs "FAT 读不出来"）----------
  Serial.println("\n--- ④ 低层卡识别（绕过 FAT，不写卡不格式化）---");
  cardProbe();

  Serial.println("\n=== 判读 ===");
  Serial.println("①失败+②成功 → 根因是没有 setPins（generic esp32s3 没有 BOARD_HAS_SDMMC）");
  Serial.println("②也失败     → 看 ④：card_init=0 说明卡在、只是 FAT 不认；0x107=卡没应答");
  Serial.println("=== sd_early 结束 ===");
}
