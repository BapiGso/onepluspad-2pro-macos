// SPDX-License-Identifier: BSD-2-Clause-Patent
// QSEED register facts: Linux msm/dpu1 at 658c139dd9f3f51acd019545febb65f7a7956be2,
// dpu_hw_util.c, dpu_hw_sspp.c and catalog/dpu_12_0_sm8750.h. Independent implementation.
#pragma once
#include <stdint.h>

namespace sm8750dpu {
namespace scale {

constexpr uint32_t kMaxPhaseStep = (1u << 24) - 1;
constexpr uint32_t kQseed4Version = 0x3004;
constexpr uint32_t kPreloadH4V2 = (2u << 24) | (4u << 16) | (2u << 8) | 4u;
constexpr uint32_t kOpModeBilinearOpaque = (1u << 31) | (3u << 16) | (1u << 14) | 1u;

struct Axis {
  uint32_t first = 0, count = 0, step = 0;
};

// Each source-split pipe fetches and scales exactly its own whole-pixel source range
// [begin, begin + count) * source / panel, with its own step and initial phase 0, as Linux programs one
// plane per pipe (dpu_plane.c: src_w of the pipe's src_rect, step src_w / dst_w, scaler3 config zeroed).
// The scaler stretches the fetched width over the pipe, so a pixel fetched past the range shows twice.
inline bool axis(uint32_t source, uint32_t panel, uint32_t begin, uint32_t count, Axis &a)
{
  if (!source || !panel || !count || begin >= panel || count > panel - begin || source > 8192)
    return false;
  a.first = uint32_t(uint64_t(begin) * source / panel);
  const uint32_t end = uint32_t(uint64_t(begin + count) * source / panel);
  a.count = end - a.first;
  a.step = uint32_t((uint64_t(a.count) << 21) / count);
  return a.step && a.step <= kMaxPhaseStep && a.count;
}

// Only these registers are changed. The exact boot state is restored, including
// previously disabled scaler configuration. Never touch version or coefficient RAM.
constexpr uint32_t kRegs[] = {
  0x000, 0x008, 0x038, 0x100, 0x104, 0x108, 0x110, 0x114, 0x118, 0x120, 0x124, 0x128,
  0xa04, 0xa10, 0xa14, 0xa18, 0xa1c, 0xa20, 0xa40, 0xa44, 0xa48, 0xa90, 0xa94, 0xa98, 0xa9c,
};
constexpr unsigned kCount = sizeof(kRegs) / sizeof(kRegs[0]);

struct Saved {
  uint32_t value[kCount] = {};
  uint32_t x = 0, y = 0, w = 0, h = 0;
  bool valid = false;
};

template <class Hw>
bool capture(Hw &hw, uint64_t b, Saved &s, uint32_t panelW, uint32_t panelH)
{
  if (hw.rd(b + 0xa00) != kQseed4Version)
    return false;
  for (unsigned i = 0; i < kCount; ++i)
    s.value[i] = hw.rd(b + kRegs[i]);
  const uint32_t src = s.value[0], xy = s.value[1], out = hw.rd(b + 0xc);
  s.x = xy & 0xffff;
  s.y = xy >> 16;
  s.w = src & 0xffff;
  s.h = src >> 16;
  s.valid = src == out && s.x + s.w <= panelW && s.y + s.h <= panelH && !(s.value[12] & 1);
  return s.valid;
}

template <class Hw>
void restore(Hw &hw, uint64_t b, const Saved &s)
{
  if (!s.valid)
    return;
  for (unsigned i = 0; i < kCount; ++i)
    hw.wr(b + kRegs[i], s.value[i]);
}

inline bool supported(const Saved &s, uint32_t sw, uint32_t sh, uint32_t pw, uint32_t ph)
{
  Axis x, y;
  return s.valid && axis(sw, pw, s.x, s.w, x) && axis(sh, ph, s.y, s.h, y);
}

template <class Hw>
void program(Hw &hw, uint64_t b, const Saved &s, uint32_t sw, uint32_t sh,
             uint32_t pw, uint32_t ph, uint32_t sx, uint32_t sy)
{
  Axis x, y;
  if (!axis(sw, pw, s.x, s.w, x) || !axis(sh, ph, s.y, s.h, y))
    return;
  const uint32_t size = (y.count << 16) | x.count;
  hw.wr(b + 0x000, size);
  hw.wr(b + 0x008, ((sy + y.first) << 16) | (sx + x.first));
  hw.wr(b + 0x038, s.value[2] | (1u << 31));  // explicit pixel-extension region
  // Seam probe, one variant per pipe start (the boundary at the pipe's left): VIG1 (x 848) preload H=2,
  // VIG2 (x 1696) one real pixel fetched left of the range (left_ftch), VIG3 (x 2544) the first pixel
  // repeated once to the left (left_rpt). LR = right_ftch<<24 | right_rpt<<16 | left_ftch<<8 | left_rpt,
  // REQ_PIXELS widened by the extension (Linux dpu_hw_sspp.c dpu_hw_sspp_setup_pe_config).
  const uint32_t lr = s.x == 1696 ? (1u << 8) : s.x == 2544 ? 1u : 0u;
  const uint32_t req = lr ? size + 1 : size;
  for (unsigned c = 0; c < 3; ++c) {
    const uint32_t ext = 0x100 + c * 0x10;
    hw.wr(b + ext, lr);
    hw.wr(b + ext + 4, 0);
    hw.wr(b + ext + 8, req);
  }
  hw.wr(b + 0xa10, x.step);
  hw.wr(b + 0xa14, y.step);
  hw.wr(b + 0xa18, x.step);
  hw.wr(b + 0xa1c, y.step);
  hw.wr(b + 0xa20, s.x == 848 ? (2u << 24) | (2u << 16) | (2u << 8) | 2u : kPreloadH4V2);
  hw.wr(b + 0xa40, size);
  hw.wr(b + 0xa44, size);
  hw.wr(b + 0xa48, (s.h << 16) | s.w);
  hw.wr(b + 0xa90, 0);
  hw.wr(b + 0xa94, 0);
  hw.wr(b + 0xa98, 0);
  hw.wr(b + 0xa9c, 0);
  hw.wr(b + 0xa04, kOpModeBilinearOpaque);  // RGB8, bilinear, blend, scaler enabled; base is opaque
}

} // namespace scale
} // namespace sm8750dpu
