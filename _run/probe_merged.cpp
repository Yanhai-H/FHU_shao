// 只验证 38 B 合并帧的偏移与 CRC，不碰串口/OpenVINO
#include <cstdio>
#include <cstring>
#include "io/gimbal/gimbal.hpp"
#include "tools/crc.hpp"

int main()
{
  printf("sizeof(VisionNavFrame)=%zu  VisionToGimbal=%zu  NavToChassis=%zu\n",
         sizeof(io::VisionNavFrame), sizeof(io::VisionToGimbal), sizeof(io::NavToChassis));
  io::VisionNavFrame f{};
  printf("offsets: head=%zu mode=%zu yaw=%zu yaw_vel=%zu yaw_acc=%zu pitch=%zu "
         "pitch_vel=%zu pitch_acc=%zu nav_mode=%zu vx=%zu wz=%zu crc=%zu\n",
         offsetof(io::VisionNavFrame, head), offsetof(io::VisionNavFrame, mode),
         offsetof(io::VisionNavFrame, yaw), offsetof(io::VisionNavFrame, yaw_vel),
         offsetof(io::VisionNavFrame, yaw_acc), offsetof(io::VisionNavFrame, pitch),
         offsetof(io::VisionNavFrame, pitch_vel), offsetof(io::VisionNavFrame, pitch_acc),
         offsetof(io::VisionNavFrame, nav_mode), offsetof(io::VisionNavFrame, vx),
         offsetof(io::VisionNavFrame, wz), offsetof(io::VisionNavFrame, crc16));
  // 用与 Python 侧同一组值填一遍
  f.mode = 1; f.yaw = 0.350f; f.yaw_vel = 0.f; f.yaw_acc = 0.f;
  f.pitch = 0.120f; f.pitch_vel = 0.f; f.pitch_acc = 0.f;
  f.nav_mode = 1; f.vx = 0.375f; f.wz = 0.479f;
  f.crc16 = tools::get_crc16(reinterpret_cast<uint8_t *>(&f), sizeof(f) - sizeof(f.crc16));
  const uint8_t * p = reinterpret_cast<const uint8_t *>(&f);
  printf("bytes(%zu):", sizeof(f));
  for (size_t i = 0; i < sizeof(f); ++i) printf(" %02X", p[i]);
  printf("\n");
  return 0;
}
