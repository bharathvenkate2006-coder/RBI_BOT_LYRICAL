// Lines between the Raspberry Pi and an ESP32: "W 1.000 -1.000*5A\n". The two hex digits are the XOR of all characters before the star.
// The same file is in wheel_board and arm_board.
#pragma once
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

inline unsigned char linkSum(const char * s, size_t n)
{
  unsigned char x = 0;
  while (n--) {x ^= (unsigned char)*s++;}
  return x;
}

// Checks a received line and reads its numbers. Returns how many, or -1 if the line is damaged.
inline int linkRead(char * line, char kind, float * out, int most)
{
  char * star = strrchr(line, '*');
  if (!star || strlen(star) < 3 || line[0] != kind) {return -1;}
  if ((unsigned char)strtol(star + 1, nullptr, 16) != linkSum(line, star - line)) {return -1;}
  *star = 0;
  int n = 0;
  char * p = line + 1;
  while (n < most) {
    char * end;
    const float v = strtof(p, &end);
    if (end == p) {break;}
    if (!isfinite(v)) {return -1;}
    out[n++] = v;
    p = end;
  }
  return n;
}
