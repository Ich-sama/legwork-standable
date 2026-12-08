#pragma once
// Each binary defines stub_log(); STUB_LOG reports the first call of an unimplemented method.
void stub_log(const char *what);
#define STUB_LOG(n) do { static bool once_; if (!once_) { once_ = true; stub_log(n); } } while (0)
