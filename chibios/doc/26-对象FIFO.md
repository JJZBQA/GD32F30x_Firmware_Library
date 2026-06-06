# 对象 FIFO（Objects FIFOs）

对象 FIFO（Object FIFO）是 ChibiOS/RT OS 库提供的一种线程安全的、基于对象的先进先出（FIFO）队列机制。它允许线程之间传递固定大小的对象，适用于需要在生产者和消费者之间安全传递数据的场景。

对象 FIFO 本质上是一个固定容量的队列，生产者线程将对象"发布"（Post）到队列中，消费者线程从队列中"获取"（Fetch）对象。当队列满时，发布操作可以阻塞或超时；当队列空时，获取操作同样可以阻塞或超时。

## 初始化

### chObjectsFifoObjectInit

```c
void chObjectsFifoObjectInit(objects_fifo_t *ofop, size_t objsize, size_t objnum, void *objbuf, void *buf);
```

初始化一个对象 FIFO 对象。

**参数：**
- `ofop` — 指向 `objects_fifo_t` 结构的指针
- `objsize` — 每个对象的大小（字节）
- `objnum` — FIFO 中对象的数量
- `objbuf` — 对象存储缓冲区
- `buf` — FIFO 索引缓冲区

### chObjectsFifoObjectInitMemory

```c
void chObjectsFifoObjectInitMemory(objects_fifo_t *ofop, size_t objsize, size_t objnum, void *objbuf, void *buf);
```

在指定内存区域初始化一个对象 FIFO 对象。此函数允许使用外部提供的内存缓冲区。

## 发布操作（Post）

### chObjectsFifoPost

```c
msg_t chObjectsFifoPost(objects_fifo_t *ofop, void *objp);
```

将一个对象发布到对象 FIFO 中。如果 FIFO 已满，调用线程将阻塞直到有空间可用。

**参数：**
- `ofop` — 指向 `objects_fifo_t` 结构的指针
- `objp` — 指向要发布的对象的指针

**返回值：**
- `MSG_OK` — 操作成功
- `MSG_RESET` — FIFO 被重置

### chObjectsFifoPostTimeout

```c
msg_t chObjectsFifoPostTimeout(objects_fifo_t *ofop, void *objp, sysinterval_t timeout);
```

将一个对象发布到对象 FIFO 中，带超时控制。如果 FIFO 已满，调用线程将阻塞指定的超时时间。

**参数：**
- `ofop` — 指向 `objects_fifo_t` 结构的指针
- `objp` — 指向要发布的对象的指针
- `timeout` — 超时时间（系统 tick 数）

**返回值：**
- `MSG_OK` — 操作成功
- `MSG_TIMEOUT` — 超时
- `MSG_RESET` — FIFO 被重置

## 获取操作（Fetch）

### chObjectsFifoFetch

```c
msg_t chObjectsFifoFetch(objects_fifo_t *ofop, void *objp);
```

从对象 FIFO 中获取一个对象。如果 FIFO 为空，调用线程将阻塞直到有对象可用。

**参数：**
- `ofop` — 指向 `objects_fifo_t` 结构的指针
- `objp` — 指向用于存储获取对象的缓冲区的指针

**返回值：**
- `MSG_OK` — 操作成功
- `MSG_RESET` — FIFO 被重置

### chObjectsFifoFetchTimeout

```c
msg_t chObjectsFifoFetchTimeout(objects_fifo_t *ofop, void *objp, sysinterval_t timeout);
```

从对象 FIFO 中获取一个对象，带超时控制。如果 FIFO 为空，调用线程将阻塞指定的超时时间。

**参数：**
- `ofop` — 指向 `objects_fifo_t` 结构的指针
- `objp` — 指向用于存储获取对象的缓冲区的指针
- `timeout` — 超时时间（系统 tick 数）

**返回值：**
- `MSG_OK` — 操作成功
- `MSG_TIMEOUT` — 超时
- `MSG_RESET` — FIFO 被重置

## 使用示例

```c
#include "ch.h"
#include "oslib.h"

/* 定义 FIFO 参数 */
#define OBJ_SIZE    sizeof(my_object_t)
#define OBJ_COUNT   16

/* 静态分配缓冲区 */
static objects_fifo_t fifo;
static my_object_t objbuf[OBJ_COUNT];
static uint8_t buf[OBJECTS_FIFO_SIZE(OBJ_COUNT)];

void producer_thread(void *arg) {
  my_object_t obj;
  (void)arg;

  while (true) {
    /* 填充对象数据 */
    obj.data = get_sensor_data();
    /* 发布到 FIFO */
    chObjectsFifoPost(&fifo, &obj);
    chThdSleepMilliseconds(10);
  }
}

void consumer_thread(void *arg) {
  my_object_t obj;
  (void)arg;

  while (true) {
    /* 从 FIFO 获取对象 */
    if (chObjectsFifoFetch(&fifo, &obj) == MSG_OK) {
      process_object(&obj);
    }
  }
}

int main(void) {
  chSysInit();
  oslibInit();

  /* 初始化对象 FIFO */
  chObjectsFifoObjectInit(&fifo, OBJ_SIZE, OBJ_COUNT, objbuf, buf);

  /* 创建线程 */
  chThdCreateStatic(wa_producer, sizeof(wa_producer),
                    NORMALPRIO, producer_thread, NULL);
  chThdCreateStatic(wa_consumer, sizeof(wa_consumer),
                    NORMALPRIO, consumer_thread, NULL);

  while (true) {
    chThdSleepMilliseconds(1000);
  }
}
```

## 注意事项

1. **内存对齐**：对象缓冲区和索引缓冲区需要正确的内存对齐
2. **线程安全**：对象 FIFO 的所有操作都是线程安全的，可以在中断上下文中使用 `I` 后缀版本
3. **容量限制**：FIFO 的容量在初始化时固定，运行时无法动态调整
4. **对象大小**：每个对象的大小在初始化时确定，所有对象必须具有相同的大小
