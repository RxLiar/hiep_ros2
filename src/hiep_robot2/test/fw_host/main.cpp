// Chạy firmware thật trên PC: Serial1 = pty (in đường dẫn ra stdout); stdin nhận "<chân> <0|1>".
#include FW_INO
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#include <string>
int g_pin[100];
HostSerial Serial, Serial1, Serial2;
int HostSerial::available() { if (fd < 0) return 0; pollfd p{fd, POLLIN, 0}; return poll(&p, 1, 0) > 0 && (p.revents & POLLIN); }
int HostSerial::read() { uint8_t c; return ::read(fd, &c, 1) == 1 ? c : -1; }
size_t HostSerial::write(const uint8_t *b, size_t n) { if (fd >= 0) (void)!::write(fd, b, n); return n; }
int main() {
  for (int &p : g_pin) p = HIGH;
  g_pin[PIN_EMG] = g_pin[PIN_STOP] = g_pin[PIN_BUMPER_LEFT] = g_pin[PIN_BUMPER_RIGHT] = LOW;   // NC đã đấu dây, chưa nhấn
  int m = posix_openpt(O_RDWR | O_NOCTTY); grantpt(m); unlockpt(m);
  int keep = open(ptsname(m), O_RDWR | O_NOCTTY); termios t; tcgetattr(keep, &t); cfmakeraw(&t); tcsetattr(keep, TCSANOW, &t);
  Serial1.fd = m; printf("%s\n", ptsname(m)); fflush(stdout);
  setup();
  std::string in; (void)in;
  char buf[64]; size_t n = 0;
  for (;;) {
    pollfd p{0, POLLIN, 0};
    if (poll(&p, 1, 0) > 0) {
      char c; if (::read(0, &c, 1) != 1) return 0;
      if (c == '\n') { buf[n] = 0; int a, b; if (sscanf(buf, "%d %d", &a, &b) == 2) g_pin[a] = b; n = 0; } else if (n < 60) buf[n++] = c;
    }
    loop(); usleep(200);
  }
}
