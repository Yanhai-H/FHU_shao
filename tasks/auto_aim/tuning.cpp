#include "tuning.hpp"

namespace auto_aim
{

Tuning & tuning()
{
  static Tuning instance;
  return instance;
}

}  // namespace auto_aim
