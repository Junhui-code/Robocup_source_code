#include <re_states/enum_aliases.h>

namespace enum_aliases
{
  StateEnum convert(const std::string &str)
  {
    if (str == "SUCCEEDED") return SUCCEEDED;
    else if (str == "ABORTED") return ABORTED;
    else if (str == "RECALLED") return RECALLED;
    else if (str == "REJECTED") return REJECTED;
    else if (str == "PREEMPTED") return PREEMPTED;
    else if (str == "LOST") return LOST;
    else return ACTIVE;
  }
}
