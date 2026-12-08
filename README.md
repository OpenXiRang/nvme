# nvme

NVMe 1.4 controller IP (`RegIf` APB4 slave + optional `RegManager` DMA engine).

## Supported Commands & Features

- Controller enable (`CC.EN` -> `CSTS.RDY`) and shutdown (`CC.SHN` -> `CSTS.SHST=2`) handshake.
- Interrupt mask set/clear (`INTMS`/`INTMC`) + OpenXiRang 5-reg IRQ block (`irqSet` feature).
- Admin (`0x06` Identify, `0x05` Create IOCQ, `0x01` Create IOSQ) and NVM (`0x00` Flush, `0x01` Write, `0x02` Read) via PIO (`0x50..0x60`) or Submit Queue DMA (`dma: true`, fetches 16-word SQE from `ASQ`, transfers PRP1 word, posts 4-word CQE with phase flip to `ACQ`).
