#ifndef CPP_MAIN_H // Prevents multiple inclusions of this header
#define CPP_MAIN_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" { // Disables C++ name mangling so C code can link to this
#endif

// Bridge from C startup code into your C++ application
void cpp_main(void);

// Called by the USB CDC interface.
void usb_echo_reset(void);
void usb_echo_receive(uint8_t* data, uint32_t length);

#ifdef __cplusplus
} // Closes extern "C" block
#endif

#endif // CPP_MAIN_HP