#pragma once
#include <stdint.h>
void fs_disk_set_ready(uint32_t ready,uint32_t sectors);
void fs_disk_session_reset(void);
unsigned fs_disk_is_offline(void);
void fs_disk_set_keepalive(void (*fn)(void));
extern volatile uint32_t fs_disk_write_enabled,fs_disk_last_error;
extern volatile uint32_t fs_disk_reads,fs_disk_writes,fs_disk_read_sectors,fs_disk_write_sectors;
extern volatile uint32_t fs_disk_recoveries,fs_disk_recovery_fails;
int fs_disk_probe(uint32_t *info);
void bench_puts(const char *s);
