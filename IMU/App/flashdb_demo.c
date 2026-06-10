#include "ch.h"
#include "flashdb.h"
#include "flashdb_port.h"
#include <stdio.h>
#include <string.h>

THD_WORKING_AREA(wa_flashdb_demo, 1024);

static void demo_boot_count(struct fdb_kvdb *kvdb)
{
    int32_t count = 0;
    struct fdb_blob blob;

    fdb_blob_make(&blob, &count, sizeof(count));
    fdb_kv_get_blob(kvdb, "boot_count", &blob);

    count++;
    fdb_blob_make(&blob, &count, sizeof(count));
    fdb_kv_set_blob(kvdb, "boot_count", &blob);

    printf("[FlashDB] boot_count = %d (this is boot #%d)\r\n", count, count);
}

static void demo_string(struct fdb_kvdb *kvdb)
{
    char *val;

    val = fdb_kv_get(kvdb, "greeting");
    if (val) {
        printf("[FlashDB] greeting = \"%s\"\r\n", val);
    } else {
        printf("[FlashDB] greeting not found, setting default...\r\n");
        fdb_kv_set(kvdb, "greeting", "Hello from GD32F303!");
    }
}

static void demo_delete(struct fdb_kvdb *kvdb)
{
    fdb_kv_del(kvdb, "temp_key");
    printf("[FlashDB] deleted 'temp_key' (if existed)\r\n");
}

static void demo_blob(struct fdb_kvdb *kvdb)
{
    int32_t data[] = {1, 2, 3, 4, 5};
    struct fdb_blob blob;

    fdb_kv_set_blob(kvdb, "sensor_data", fdb_blob_make(&blob, data, sizeof(data)));

    int32_t readback[5] = {0};
    fdb_blob_make(&blob, readback, sizeof(readback));
    size_t len = fdb_kv_get_blob(kvdb, "sensor_data", &blob);

    printf("[FlashDB] sensor_data blob: got %zu bytes: ", len);
    for (size_t i = 0; i < len / sizeof(int32_t); i++) {
        printf("%d ", readback[i]);
    }
    printf("\r\n");
}

static void demo_iterate(struct fdb_kvdb *kvdb)
{
    struct fdb_kv_iterator iterator;
    struct fdb_kv *kv = &iterator.curr_kv;
    size_t count = 0;

    fdb_kv_iterator_init(kvdb, &iterator);

    printf("[FlashDB] --- KV list ---\r\n");
    while (fdb_kv_iterate(kvdb, &iterator)) {
        char *val = fdb_kv_get(kvdb, kv->name);
        printf("[FlashDB]   \"%s\" => ", kv->name);
        if (val) {
            if (kv->value_len <= 64) {
                for (size_t i = 0; i < kv->value_len && i < 20; i++) {
                    printf("%02x ", (uint8_t)val[i]);
                }
            } else {
                printf("(%zu bytes)", kv->value_len);
            }
        }
        printf("\r\n");
        count++;
    }
    printf("[FlashDB] --- total KVs: %zu ---\r\n", count);
}

void flashdb_demo_thread(void *arg)
{
    (void)arg;
    chRegSetThreadName("flashdb_demo");

    struct fdb_kvdb *kvdb = flashdb_get_kvdb();

    printf("\r\n========== FlashDB Demo Start ==========\r\n");

    demo_boot_count(kvdb);
    demo_string(kvdb);
    demo_delete(kvdb);
    demo_blob(kvdb);
    demo_iterate(kvdb);

    printf("========== FlashDB Demo End ==========\r\n\r\n");

    while (true) {
        chThdSleepMilliseconds(10000);
    }
}
