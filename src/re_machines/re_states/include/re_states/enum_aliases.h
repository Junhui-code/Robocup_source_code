#ifndef ENUM_ALIASES_H
#define ENUM_ALIASES_H

#include <string>

enum StateEnum
{
  ACTIVE,
  SUCCEEDED,
  ABORTED,
  RECALLED,
  REJECTED,
  PREEMPTED,
  LOST
};

namespace enum_aliases
{
  StateEnum convert(const std::string &str);
}

#endif
