# dump_trace.gdb - Script untuk dump trace data dari STM32 ke file
# Gunakan: arm-none-eabi-gdb -x dump_trace.gdb .pio/build/genericSTM32F411CE/firmware.elf

# Halt MCU
monitor halt

# Print informasi RecorderDataPtr
echo \n=== Trace Recorder Info ===\n
print/x RecorderDataPtr
print/x &xRecorderData

# Dump SELURUH xRecorderData (TraceStreamPortBuffer_t) ke file binary
# Tracealyzer akan otomatis mengenali format RingBuffer dari START/END markers
dump binary memory trace_dump.bin &xRecorderData ((char*)&xRecorderData + sizeof(xRecorderData))

echo \n=== trace_dump.bin berhasil dibuat! ===\n
echo Buka file ini di Tracealyzer: File > Open > Open File...\n
