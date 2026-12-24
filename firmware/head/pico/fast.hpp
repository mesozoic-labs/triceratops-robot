// Code marked HEAD_FAST is copied into the controller's fast memory at the start.
#pragma once
#ifndef __ASSEMBLER__
#include <pico/platform/sections.h>
#define HEAD_FAST(name) __not_in_flash_func(name)
#endif
