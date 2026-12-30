// Runs the simulated Security+ 2.0 opener's door on the host. Arguments: SECONDS:ACTION (0 CLOSE, 1 OPEN, 3 STOP), then
// the end in seconds. Prints each door state that the opener sends, with its time in seconds.
#include "fake_secplus2.h"
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

static uint32_t now_ms = 0;
uint32_t millis() { return now_ms; }

void log_line(const char *format, ...) {
  char line[256];
  va_list args;
  va_start(args, format);
  vsnprintf(line, sizeof(line), format, args);
  va_end(args);
  if (strncmp(line, "STATUS door=", 12) == 0)
    printf("%.1f %.*s\n", now_ms / 1000.0, (int) strcspn(line + 12, " "), line + 12);
}

struct Opener : esphome::fake_secplus2::FakeSecplus2 {
  void press(uint8_t action) { this->door_action_(action); }
  double position() { return (double) this->pos_now_() / this->travel_ms_; }
};

int main(int argc, char **argv) {
  static Opener opener;
  opener.set_door(1);
  const auto end = (uint32_t) (atof(argv[argc - 1]) * 1000);
  for (int next = 1; now_ms <= end; now_ms++) {
    if (next < argc - 1 && now_ms >= atof(argv[next]) * 1000)
      opener.press(atoi(strchr(argv[next++], ':') + 1));
    opener.loop();
  }
  printf("position %.2f\n", opener.position());
}
