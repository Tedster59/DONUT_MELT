#include "donut_flash.h"
#include "donut_core1.h"
#include "hardware/sync.h"
#include "pico/flash.h"

extern char __flash_binary_end; // provided by the SDK linker script

bool donut_flash_region_safe(uint32_t offset, uint32_t size) {
    (void)size;
    return (uintptr_t)&__flash_binary_end <= XIP_BASE + offset && offset % FLASH_SECTOR_SIZE == 0;
}

// Nothing may run from flash while it's being written, so interrupts are off on core 0 and core 1
// is paused (multicore lockout through flash_safe_execute; core 1 waits in RAM). The DShot output
// would stop mid-stream anyway, so the motor outputs are suspended first (the main loop restarts
// them once the writing is over), and every write starts the input lockout
// (donut_note_loop_blocked): the bot can't go live again until the receiver has been healthy for a
// while and the killswitch has been seen killed.

#define FLASH_LOCKOUT_TIMEOUT_MS 100 // how long core 1 gets to pause before the write is skipped

typedef struct {
    uint32_t offset;
    const uint8_t* page; // NULL = erase the sector
} flash_op_t;

static void flash_op(void* param) {
    const flash_op_t* op = (const flash_op_t*)param;
    if (op->page == NULL) {
        flash_range_erase(op->offset, FLASH_SECTOR_SIZE);
    } else {
        flash_range_program(op->offset, op->page, FLASH_PAGE_SIZE);
    }
}

static void run_flash_op(flash_op_t* op) {
    motor_outputs_suspend();
    if (core1_running()) {
        int rc = flash_safe_execute(flash_op, op, FLASH_LOCKOUT_TIMEOUT_MS);
        if (rc != PICO_OK) {
            printf("FLASH write skipped: core 1 didn't pause (%d)\n", rc);
        }
    } else {
        uint32_t ints = save_and_disable_interrupts();
        flash_op(op);
        restore_interrupts(ints);
    }
    donut_note_loop_blocked();
}

void donut_flash_erase_sector(uint32_t offset) {
    watchdog_update();
    flash_op_t op = { .offset = offset, .page = NULL };
    run_flash_op(&op);
}

void donut_flash_program_page(uint32_t offset, const uint8_t* page) {
    flash_op_t op = { .offset = offset, .page = page };
    run_flash_op(&op);
}

const void* donut_flash_read_ptr(uint32_t offset) {
    return (const void*)(XIP_BASE + offset);
}
