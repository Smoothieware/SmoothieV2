// Synthetic codec consumer; QEMU memory and packets are not board acceptance.
#include "RosServiceStorage.inc"
#include "stm32h745xx.h"
#include <cstring>
#include <initializer_list>
#include <rosidl_typesupport_microxrcedds_c/message_type_support.h>
#include <smoothie_interfaces/srv/detail/home__rosidl_typesupport_microxrcedds_c.h>
#include <smoothie_interfaces/srv/detail/move__rosidl_typesupport_microxrcedds_c.h>
#include <smoothie_interfaces/srv/detail/list_resources__rosidl_typesupport_microxrcedds_c.h>

extern "C" uint32_t _sidata, _sdata, _edata, _sbss, _ebss;
extern int main();
static uint8_t wire[16384], copy[16384];
[[noreturn]] static void finish(unsigned result)
{
    unsigned args[2] = {0x20026, result};
    register unsigned reason __asm__("r0") = 0x20;
    register unsigned *argument __asm__("r1") = args;
    __asm__ volatile("bkpt 0xab" : : "r"(reason), "r"(argument) : "memory");
    for(;;) {}
}
// Preallocated decoding must not fall back to any global heap entry point.
extern "C" void *__wrap_malloc(size_t) { finish(91); }
extern "C" void *__wrap_calloc(size_t, size_t) { finish(92); }
extern "C" void *__wrap_realloc(void *, size_t) { finish(93); }
extern "C" void __wrap_free(void *) { finish(94); }
extern "C" void *__wrap__malloc_r(void *, size_t) { finish(95); }
extern "C" void *__wrap__calloc_r(void *, size_t, size_t) { finish(96); }
extern "C" void *__wrap__realloc_r(void *, size_t, size_t) { finish(97); }
extern "C" void __wrap__free_r(void *, void *) { finish(98); }

static void text(rosidl_runtime_c__String &value, size_t size)
{
    if(value.capacity <= size) finish(20);
    std::memset(value.data, 'x', size);
    value.data[size] = '\0';
    value.size = size;
}
static void roundtrip(const rosidl_message_type_support_t *support, const void *source, void *target)
{
    const auto *callbacks = static_cast<const message_type_support_callbacks_t *>(support->data);
    for(size_t alignment = 0; alignment < 8; ++alignment) {
        ucdrBuffer writer, reader, second;
        std::memset(wire, 0xa5, sizeof wire);
        std::memset(copy, 0xa5, sizeof copy);
        ucdr_init_buffer_origin_offset(&writer, wire, sizeof wire, 0, alignment);
        if(!callbacks->cdr_serialize(source, &writer) || ucdr_buffer_has_error(&writer)) finish(21);
        const auto size = ucdr_buffer_length(&writer);
        ucdr_init_buffer_origin_offset(&reader, wire, size, 0, alignment);
        if(!callbacks->cdr_deserialize(&reader, target) || ucdr_buffer_has_error(&reader) ||
           ucdr_buffer_length(&reader) != size) finish(22);
        ucdr_init_buffer_origin_offset(&second, copy, sizeof copy, 0, alignment);
        if(!callbacks->cdr_serialize(target, &second) || ucdr_buffer_has_error(&second) ||
           ucdr_buffer_length(&second) != size || std::memcmp(wire, copy, size)) finish(23);
    }
}
#define SUPPORT(Type) ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_microxrcedds_c, smoothie_interfaces, srv, Type)()
#include "service_storage_codecs.inc"
extern "C" void reset()
{
    SCB->CPACR |= ((3UL << (10 * 2)) | (3UL << (11 * 2)));
    __DSB(); __ISB();
    uint32_t *source = &_sidata;
    for(uint32_t *destination = &_sdata; destination < &_edata;) *destination++ = *source++;
    for(uint32_t *destination = &_sbss; destination < &_ebss;) *destination++ = 0;
    const int status = main();
    if(status) finish(static_cast<unsigned>(status));
    run_all_service_codecs();
    finish(0);
}
__attribute__((section(".vectors"), used))
void (*const vectors[])(void) = {(void (*)(void))0x20400000, reset};
