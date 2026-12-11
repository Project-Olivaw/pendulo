//! The heap (esp-alloc). Its only user is esp-radio: the Bluetooth controller's buffers and its
//! tasks. Everything of ours is static. The sizes are the ones `olivaw-fw` uses on the same chip;
//! like the rest of this binary they have not been tried on a board.

/// Register the heap. Call once, right after `esp_hal::init`.
pub fn init() {
    #[allow(unsafe_code)]
    {
        // The RAM the second-stage bootloader used, free once the app runs, plus a block of DRAM.
        esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: 96 * 1024);
        esp_alloc::heap_allocator!(size: 24 * 1024);
    }
}
