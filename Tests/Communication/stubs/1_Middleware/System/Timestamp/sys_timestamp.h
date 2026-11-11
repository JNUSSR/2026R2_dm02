#include <stdint.h>
struct TestTimestamp { uint64_t Get_Current_Timestamp() const { return 0; } };
extern TestTimestamp SYS_Timestamp;
