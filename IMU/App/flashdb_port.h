#ifndef _FLASHDB_PORT_H_
#define _FLASHDB_PORT_H_

struct fdb_kvdb;

void flashdb_init(void);
struct fdb_kvdb *flashdb_get_kvdb(void);

#endif /* _FLASHDB_PORT_H_ */
