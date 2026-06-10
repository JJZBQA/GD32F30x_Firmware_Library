#include "flashdb.h"
#include "ch.h"

static mutex_t flashdb_mtx;
static struct fdb_kvdb kvdb;

static void lock(fdb_db_t db)
{
    (void)db;
    chMtxLock(&flashdb_mtx);
}

static void unlock(fdb_db_t db)
{
    (void)db;
    chMtxUnlock(&flashdb_mtx);
}

static fdb_time_t get_tick(void)
{
    return (fdb_time_t)chVTGetSystemTimeX();
}

void flashdb_init(void)
{
    chMtxObjectInit(&flashdb_mtx);

    fal_init();

    fdb_kvdb_control(&kvdb, FDB_KVDB_CTRL_SET_LOCK, lock);
    fdb_kvdb_control(&kvdb, FDB_KVDB_CTRL_SET_UNLOCK, unlock);

    fdb_kvdb_init(&kvdb, "kvdb", "kvdb", NULL, NULL);
}

struct fdb_kvdb *flashdb_get_kvdb(void)
{
    return &kvdb;
}
