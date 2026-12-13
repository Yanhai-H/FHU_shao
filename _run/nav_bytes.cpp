// 只验证"线上字节"：把 C++ 的 NavToChassis 结构体 + tools::get_crc16 打出来，
// 和 Python elec_protocol.encode_nav / HTML makeNav 的字节逐个对比。
#include <cstdio>
#include <cstdint>
#include "io/gimbal/gimbal.hpp"
#include "tools/crc.hpp"

int main()
{
  io::NavToChassis nav;
  nav.mode = 1;
  nav.vx = 0.45f;
  nav.wz = -0.20f;
  nav.crc16 = tools::get_crc16(
    reinterpret_cast<uint8_t *>(&nav), sizeof(nav) - sizeof(nav.crc16));

  printf("sizeof=%zu ", sizeof(nav));
  for (size_t i = 0; i < sizeof(nav); i++) printf("%02X ", reinterpret_cast<uint8_t *>(&nav)[i]);
  printf("\n");
  return 0;
}
