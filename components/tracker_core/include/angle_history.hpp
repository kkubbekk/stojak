#pragma once
#include <array>
#include <cstdint>
#include <cstddef>

constexpr uint32_t CONST_LINK_DELAY_MS = 15;

typedef struct
{
  uint32_t time;
  float angle;
} history_t;

class HISTORY
{

  size_t head = 0;
  size_t count = 0;
  std::array<history_t, 32> buf;

public:
  void push(uint32_t ts_ms, float angle_deg)
  {

    history_t data;
    data.time = ts_ms;
    data.angle = angle_deg;

    buf[head] = data;
    head = (head + 1) % 32;
    if (count < 32)
    {
      count++;
    }
  }

  float get_angle_at(uint32_t target_ts)
  {
    size_t oldest = (head + 32 - count) % 32;

    size_t newest = (head + 32 - 1) % 32;

    if (count == 0)
    {
      return 0.0f;
    }
    if (count == 1)
    {
      return buf[(head + 32 - count) % 32].angle;
    }

   if (target_ts <= buf[oldest].time) return buf[oldest].angle;
  
  if (target_ts >= buf[newest].time) return buf[newest].angle;

    for (int i = 0; i < count - 1; i++)
    {
      uint8_t idx0 = (oldest + i) % 32;
      uint8_t idx1 = (oldest+ 1 + i) % 32;
      if (target_ts >= buf[idx0].time && target_ts <= buf[idx1].time)
      {
        return buf[idx0].angle + static_cast<float>(target_ts - buf[idx0].time) / (buf[idx1].time - buf[idx0].time) * static_cast<float>(buf[idx1].angle - buf[idx0].angle);
      }
    }
    return buf[(head + 32 - 1) % 32].angle;
  }
  void clear()
  {
    count = 0;
    head = 0;
  }
};
