/*
 * tb710bt.c - BthMini lower-filter driver: Qualcomm WCN7850 Bluetooth over
 *             GENI SE6 FIFO UART on Lenovo TB710FU (SM8650, Win ARM64 26300).
 *
 * Target: Lenovo Xiaoxin Pad Pro GT (TB710FU / SM8650 / WCN7850 BT)
 *   - QUP2 wrapper 0x008C0000, SE6 (UART14) at 0x00898000, max-speed 3_200_000
 *   - GCC GCC_QUPV3_WRAP2_S6_CLK: RCG 0x1e760/0x1e764/0x1e768/0x1e76c/0x1e770,
 *     branch vote 0x52010 bit10, halt status 0x1e754 bit31
 *   - TLMM 0x0F100000: GPIO24 RTS / GPIO25 CTS / GPIO26 TX / GPIO27 RX mux=2,
 *     drive-strength 2, TX/RX pull-up (CTL bit0=0), RTS/CTS pull-down (bit0=1),
 *     OE (CTL bit9) cleared. BT_EN = GPIO17 pulse. GPIO16 (WL_EN) is NEVER touched.
 *
 * Device stack: ROOT\TB710BT -> bthport.sys (class) -> BthMini.sys (function)
 *               -> tb710bt.sys (lower filter). We implement the BTHX transport.
 *
 * shortcut: everything below is POLLED. No GIC SPI 493 is connected (the same
 *           SPI is owned by Linux's DTB; Windows has no MBI bridge for it, see
 *           tb710wcn which only bridges WCN7850 PCIe/Wi-Fi MBIs). RX arrives via
 *           a kernel polling thread. No SCO, no suspend/resume - see report.
 *
 * Register/ABI facts were verified against local sources only
 * (linux 7.2.6 gcc-sm8650.c / pinctrl-sm8650.c / qcom-geni-se / qcom_geni_serial.c
 *  btqca.c+hci_qca.c, u-boot soc/qcom/geni-se.h) and the BthMini.sys ABI
 *  confirmed by disassembly. No AGPL reference source was copied.
 */

#include "../../woa-drivers/tb710touch/wdm_arm64.h"

/* ---- extra kernel definitions (same style as tb710wcn.c) ---- */
#define FILE_DEVICE_UNKNOWN             0x00000022u
#define DO_DEVICE_INITIALIZING          0x00000080u
#define NonPagedPoolNx                  512u
#define GENERIC_READ                    0x80000000u
#define FILE_SHARE_WRITE                0x00000002u
#define FILE_SHARE_DELETE               0x00000004u
#define FILE_OPEN                       0x00000001u
#define FILE_SEQUENTIAL_ONLY            0x00000004u
#define STATUS_BUFFER_OVERFLOW          ((NTSTATUS)0x80000005L)
#define STATUS_END_OF_FILE              ((NTSTATUS)0xC0000068L)
#define FIELD_OFFSET(t, f)              ((SIZE_T)&((t *)0)->f)

#define IRP_MN_SET_POWER                0x02u
#define DevicePowerState                1u
#define PowerDeviceD0                   1u
#define KEY_READ                        0x00020019u
#define KeyValuePartialInformation      2u

typedef struct _KEY_VALUE_PARTIAL_INFORMATION {
    ULONG TitleIndex;
    ULONG Type;
    ULONG DataLength;
    UCHAR Data[1];
} KEY_VALUE_PARTIAL_INFORMATION;

/* Extra ntoskrnl imports (same set tb710wcn.c declares locally) */
NTKERNELAPI NTSTATUS IoCreateDevice(PDRIVER_OBJECT DriverObject, ULONG DeviceExtensionSize, PUNICODE_STRING DeviceName, ULONG DeviceType, ULONG DeviceCharacteristics, BOOLEAN Exclusive, PDEVICE_OBJECT *DeviceObject);
NTKERNELAPI VOID     IoDeleteDevice(PDEVICE_OBJECT DeviceObject);
NTKERNELAPI PDEVICE_OBJECT IoAttachDeviceToDeviceStack(PDEVICE_OBJECT SourceDevice, PDEVICE_OBJECT TargetDevice);
NTKERNELAPI VOID     IoDetachDevice(PDEVICE_OBJECT TargetDevice);
NTKERNELAPI VOID     KeFlushQueuedDpcs(VOID);
NTKERNELAPI KIRQL    KeGetCurrentIrql(VOID);
NTKERNELAPI BOOLEAN  MmIsAddressValid(PVOID VirtualAddress);
NTKERNELAPI PVOID    ExAllocatePoolWithTag(ULONG PoolType, SIZE_T NumberOfBytes, ULONG Tag);
NTKERNELAPI VOID     ExFreePoolWithTag(PVOID P, ULONG Tag);
NTKERNELAPI NTSTATUS ZwReadFile(HANDLE FileHandle, HANDLE Event, PVOID ApcRoutine, PVOID ApcContext, PIO_STATUS_BLOCK IoStatusBlock, PVOID Buffer, ULONG Length, PLARGE_INTEGER ByteOffset, PULONG Key);
NTKERNELAPI NTSTATUS ZwOpenKey(HANDLE *KeyHandle, ULONG DesiredAccess, POBJECT_ATTRIBUTES ObjectAttributes);
NTKERNELAPI NTSTATUS ZwQueryValueKey(HANDLE KeyHandle, PUNICODE_STRING ValueName, ULONG KeyValueInformationClass, PVOID KeyValueInformation, ULONG Length, PULONG ResultLength);

#define TBB_POOL_TAG                    0x54424542u /* 'BEBT' */

/* ============================ BthMini (BTHX) ABI ============================ */
#define IOCTL_BTHX_GET_VERSION          0x00410403u /* OUT ULONG = 1, Info = 4  */
#define IOCTL_BTHX_SET_VERSION          0x00410407u /* IN ULONG == 1            */
#define IOCTL_BTHX_QUERY_CAPABILITIES   0x0041040Bu /* OUT 16 B caps, Info = 16 */
#define IOCTL_BTHX_WRITE_HCI            0x0041040Fu /* IN ctx, OUT ULONG, Info=4*/
#define IOCTL_BTHX_READ_HCI             0x00410413u /* IN ULONG type, OUT ctx   */

typedef struct _BTHX_CAPABILITIES {
    ULONG   MaxAclTransferInSize;
    ULONG   ScoSupport;
    ULONG   MaxScoChannels;
    BOOLEAN IsDeviceIdleCapable;
    BOOLEAN IsDeviceWakeCapable;
    UCHAR   _pad[2];
} BTHX_CAPABILITIES;
_Static_assert(sizeof(BTHX_CAPABILITIES) == 16, "BTHX_CAPABILITIES size");

#pragma pack(push, 1)
typedef struct _BTHX_HCI_READ_WRITE_CONTEXT {
    ULONG DataLen;
    UCHAR Type;
    UCHAR Data[1];
} BTHX_HCI_READ_WRITE_CONTEXT;
#pragma pack(pop)
_Static_assert(sizeof(BTHX_HCI_READ_WRITE_CONTEXT) == 6, "BTHX context size");

#define HCI_PKT_COMMAND                 0x01u
#define HCI_PKT_ACL                     0x02u
#define HCI_PKT_SCO                     0x03u
#define HCI_PKT_EVENT                   0x04u
#define HCI_PKT_ISO                     0x05u
/* Inbound HCI packet types reported to bthport via READ_HCI */
#define FILE_DEVICE_BLUETOOTH           0x00000041u
#define FILE_DEVICE_SECURE_OPEN         0x00000100u
#define DO_POWER_PAGABLE                0x00002000u
#define HCI_PKT_VENDOR                  0xFFu /* 0x01 (VSE) mapped to vendor    */
#define HCI_PKT_MISC                    0xFEu /* IBS indications                */

/* ============================ SoC register map ============================= */
#define SE_BASE                         0x00898000ULL
#define SE_SIZE                         0x4000u
#define WRAP_BASE                       0x008C0000ULL
#define WRAP_SIZE                       0x2000u
#define TLMM_BASE                       0x0F100000ULL
#define TLMM_SIZE                       0x100000u
#define GCC_BASE                        0x00100000ULL
#define GCC_SIZE                        0x100000u
#define SE_IDX                          6u        /* QUP2 SE6 == UART14 */

/* TLMM */
#define TLMM_GPIO_BASE(n)               ((n) * 0x1000u)
#define TLMM_GPIO_CTL                   0x00u
#define TLMM_GPIO_OUT                   0x04u
#define TLMM_GPIO_IN                    0x08u
#define TLMM_MUX_SHFT                   2
#define TLMM_MUX_MSK                    0xFu      /* CTL[5:2]: pinctrl-msm mask =
                                                   * GENMASK(mux_bit + order_base_2(nfuncs) - 1, mux_bit),
                                                   * nfuncs = 11 -> 4 bits. (A wider mask here
                                                   * silently eats the drive-strength field.) */
#define TLMM_DRV_SHFT                   6
#define TLMM_DRV_MSK                    0x7u      /* CTL[8:6] */
#define TLMM_PULL_SHFT                  0
#define TLMM_PULL_MSK                   0x3u      /* CTL[1:0]: MSM_NO_PULL 0, PULL_DOWN 1,
                                                   * KEEPER 2, PULL_UP 3 (pinctrl-msm.c) */
#define TLMM_PULL_NONE                  0u
#define TLMM_PULL_DOWN_V                1u
#define TLMM_PULL_UP_V                  3u
#define TLMM_IO_OUTPUT                  0x00000002u /* CTL bit1 = 1 -> output    */
#define TLMM_OE                         0x00000200u /* CTL bit9                  */
#define GPIO_BT_EN                      17u
#define GPIO_SW_CTRL                    18u
#define GPIO_RTS                        24u
#define GPIO_CTS                        25u
#define GPIO_TX                         26u
#define GPIO_RX                         27u
/* msm_pinmux_set_mux() writes the INDEX INTO THE PIN'S OWN FUNCTION TABLE
 * (funcs[0] = gpio), so qup2_se6 -- the f1 of PINGROUP(24..27, qup2_se6, ...)
 * in pinctrl-sm8650.c -- is 1, not a global function number. */
#define MUX_GPIO                        0u
#define MUX_QUP2_SE6                    1u
#define DRV_STRENGTH_REGVAL(x_mA)       ((x_mA) / 2 - 1)   /* msm_drive_to_regval */
#define DRV_STRENGTH_2                  DRV_STRENGTH_REGVAL(2)   /* 0 */
#define DRV_STRENGTH_BT_EN              DRV_STRENGTH_REGVAL(16)  /* 7, DT bt-en-pins */

/* GCC (verified against gcc-sm8650.c + clk-rcg2.c) */
#define GCC_GPLL0_MODE                  0x00000u
#define GCC_GPLL0_VOTE                  0x52020u
#define GCC_S6_CMD_RCGR                 0x1e760u
#define GCC_S6_CFG_RCGR                 0x1e764u
#define GCC_S6_M                        0x1e768u
#define GCC_S6_N                        0x1e76cu
#define GCC_S6_D                        0x1e770u
#define GCC_S6_CMD_DFSR                 0x1e774u
#define GCC_S6_RCG_UPDATE               0x00000001u
#define GCC_S6_HALT_STATUS              0x1e754u
#define GCC_S6_HALT_BIT                 0x80000000u /* bit31 = 1 while halted    */
#define GCC_S6_BRANCH_CTL               0x52010u
#define GCC_QUP2_VOTE_ALL               0x0000040Fu /* CORE|S_AHB|M_AHB|CORE2X|S6 */
#define GCC_S6_BRANCH_VOTE              0x00000400u /* bit10                     */
/* GPLL0_OUT_EVEN (300 MHz, parent_map_10 cfg=6), dual-edge (mode=2), pre_div=1 */
#define S6_CFG_VAL                      0x00002601u
#define S6_M_7P3728M                    0x00000180u /* 384 */
#define S6_N_7P3728M                    0x0000C476u /* ~(15625 - 384) & 0xFFFF */
#define S6_D_7P3728M                    0x0000C2F6u /* ~15625 & 0xFFFF */
#define S6_M_51P2M                      0x00000040u /* 64 */
#define S6_N_51P2M                      0x0000FEC8u /* ~(375 - 64) & 0xFFFF */
#define S6_D_51P2M                      0x0000FE88u /* ~375 & 0xFFFF */

/* QUP2 wrapper / QPROG (geni_se_wrapper_select_protocol) */
#define WRAP_QUP_HW_VER_REG             0x04u
#define WRAP_QPROG_REVISION             0x00u
#define WRAP_QPROG_PROTOCOL             0x04u
#define WRAP_QPROG_WRITE_SEQ_START      0x08u
#define WRAP_QPROG_WRITE_SEQ_STATUS     0x0cu
#define WRAP_SE_CLK_SEL                 0x400u  /* wrapper SE_CLK_SEL (clk divider) */
#define WRAP_QPROG_BASE                 0x800u
#define WRAP_SE_SELECT(off)             (WRAP_QPROG_BASE + (off) + 0x00u)
#define WRAP_SE_CTRL(off)               (WRAP_QPROG_BASE + (off) + 0x04u)
#define WRAP_S_CLK_CTRL_CFG(off)        (WRAP_QPROG_BASE + (off) + 0x18u) /* 0x1c idx0, 0x24 idx1 */
#define WRAP_S_CLK_DIV_CFG(off)         (WRAP_QPROG_BASE + (off) + 0x1cu)  /* 0x20 idx0, 0x28 idx1 */
#define SE_OFF(idx)                     ((idx) * 8u)
#define SE_CLK_SEL(idx)                 ((idx) / 2u)
#define PROTO_MASK                      0x0000000Fu
#define BYPASS_PROTOCOL                 0x000000FFu
#define SE_PROTOCOL_BYPASS              0x80000000u
#define SE_CTRL_WRITE_BYPASS            0x40000000u
#define SE_CLK_SW_BYPASS                0x80000000u
#define FW_SEQ_START                    0x00000001u
#define FW_SEQ_DONE_ST                  0x00000001u
#define FW_CTRL_BYPASS                  0x40000000u
#define FW_SEQ_BYPASS                   0x20000000u
#define S_CLK_DIV_FW_SEL_BMSB           0x40000000u
#define S_CLK_DIV_CTL_SEL_SW            0x20000000u
#define S_CLK_DIV_FW_ALT_B              0x00000000u
#define SE_MODE_UART                    0x1u

/* Common SE registers (u-boot soc/qcom/geni-se.h, byte-exact) */
#define SE_GENI_FORCE_DEFAULT_REG       0x20u
#define SE_GENI_OUTPUT_CTRL             0x24u
#define SE_GENI_CGC_CTRL                0x28u
#define SE_GENI_STATUS                  0x40u
#define SE_GENI_SER_M_CLK_CFG           0x48u
#define SE_GENI_SER_S_CLK_CFG           0x4cu
#define SE_GENI_IF_DISABLE_RO           0x64u
#define SE_GENI_FW_REVISION_RO          0x68u
#define SE_GENI_CLK_SEL                 0x7cu
#define SE_GENI_CFG_SEQ_START           0x84u
#define SE_UART_LOOPBACK_CFG            0x22cu
#define SE_GENI_BYTE_GRAN               0x254u
#define SE_GENI_DMA_MODE_EN             0x258u
#define SE_GENI_TX_PACKING_CFG0         0x260u
#define SE_GENI_TX_PACKING_CFG1         0x264u
#define SE_GENI_RX_PACKING_CFG0         0x284u
#define SE_GENI_RX_PACKING_CFG1         0x288u
#define SE_GENI_M_CMD0                  0x600u
#define SE_GENI_M_CMD_CTRL_REG          0x604u
#define SE_GENI_M_IRQ_STATUS            0x610u
#define SE_GENI_M_IRQ_EN                0x614u
#define SE_GENI_M_IRQ_CLEAR             0x618u
#define SE_GENI_S_CMD0                  0x630u
#define SE_GENI_S_CMD_CTRL_REG          0x634u
#define SE_GENI_S_IRQ_STATUS            0x640u
#define SE_GENI_S_IRQ_EN                0x644u
#define SE_GENI_S_IRQ_CLEAR             0x648u
#define SE_GENI_TX_FIFOn                0x700u
#define SE_GENI_RX_FIFOn                0x780u
#define SE_GENI_TX_FIFO_STATUS          0x800u
#define SE_GENI_RX_FIFO_STATUS          0x804u
#define SE_GENI_TX_WATERMARK_REG        0x80cu
#define SE_GENI_RX_WATERMARK_REG        0x810u
#define SE_GENI_RX_RFR_WATERMARK_REG    0x814u
#define SE_GENI_IOS                     0x908u
#define SE_DMA_TX_IRQ_STAT              0xc40u
#define SE_DMA_TX_IRQ_CLR               0xc44u
#define SE_DMA_TX_IRQ_EN_SET            0xc4cu
#define SE_DMA_TX_FSM_RST               0xc58u
#define SE_DMA_RX_IRQ_STAT              0xd40u
#define SE_DMA_RX_IRQ_CLR               0xd44u
#define SE_DMA_RX_IRQ_EN_SET            0xd4cu
#define SE_DMA_RX_FSM_RST               0xd58u
#define SE_GSI_EVENT_EN                 0xe18u
#define SE_IRQ_EN                       0xe1cu
#define SE_HW_PARAM_0                   0xe24u
#define SE_HW_PARAM_1                   0xe28u
#define SE_DMA_GENERAL_CFG              0xe30u
#define PACKING_4X8_LSB_CFG0            0x0004380Eu
#define PACKING_4X8_LSB_CFG1            0x000C3E0Eu

#define FORCE_DEFAULT                   0x00000001u
#define DEFAULT_CGC_EN                  0x0000007Fu /* GENMASK(6,0) */
#define M_STATUS_CMD_ACTIVE             0x00000001u  /* GENI_STATUS bit0  */
#define S_STATUS_CMD_ACTIVE             0x00001000u  /* GENI_STATUS bit12 */
#define SER_CLK_EN                      0x00000001u
#define CLK_DIV_SHFT                    4
#define FIFO_IF_DISABLE                 0x00000001u
#define FW_REV_PROTOCOL_MSK             0x0000FF00u
#define FW_REV_PROTOCOL_SHFT            8
#define M_OPCODE_SHFT                   27
#define S_OPCODE_SHFT                   27
#define M_GENI_CMD_CANCEL               0x00000004u
#define M_GENI_CMD_ABORT                0x00000002u
#define S_GENI_CMD_CANCEL               0x00000004u
#define S_GENI_CMD_ABORT                0x00000002u
/* M_CMD_* / S_CMD_* IRQ status bits (geni-se.h M_GENI_/S_GENI_IRQ_EN fields) */
#define M_CMD_DONE_EN                   0x00000001u  /* bit0  */
#define M_CMD_OVERRUN_EN                0x00000002u  /* bit1  */
#define M_ILLEGAL_CMD_EN                0x00000004u  /* bit2  */
#define M_CMD_FAILURE_EN                0x00000008u  /* bit3  */
#define M_CMD_CANCEL_EN                 0x00000010u  /* bit4  */
#define M_CMD_ABORT_EN                  0x00000020u  /* bit5  */
#define M_RX_FIFO_LAST_EN               0x08000000u  /* bit27 */
#define S_CMD_DONE_EN                   0x00000001u
#define S_CMD_OVERRUN_EN                0x00000002u
#define S_ILLEGAL_CMD_EN                0x00000004u
#define S_CMD_FAILURE_EN                0x00000008u
#define S_CMD_CANCEL_EN                 0x00000010u
#define S_CMD_ABORT_EN                  0x00000020u
#define S_RX_FIFO_WR_ERR_EN             0x02000000u  /* bit25 */
#define M_TX_FIFO_WATERMARK_EN          0x40000000u  /* bit30 */
/* Writing all-ones to *_IRQ_CLEAR clears every implemented status bit. */
#define M_GENI_M_IRQ_ALL                0xFFFFFFFFu
#define M_GENI_S_IRQ_ALL                0xFFFFFFFFu
#define M_ERROR_BITS                    (M_CMD_OVERRUN_EN | M_ILLEGAL_CMD_EN | M_CMD_FAILURE_EN | \
                                         M_CMD_CANCEL_EN | M_CMD_ABORT_EN)
#define S_ERROR_BITS                    (S_CMD_OVERRUN_EN | S_ILLEGAL_CMD_EN | S_CMD_FAILURE_EN | \
                                         S_CMD_CANCEL_EN | S_CMD_ABORT_EN | S_RX_FIFO_WR_ERR_EN)
#define DMA_TX_ALL                      0x0000000Fu
#define DMA_RX_ALL                      0x000007FFu
#define RESET_RX_BM_MSK                 0x00000001u
#define RESET_TX_BM_MSK                 0x00000001u
#define TX_FIFO_WC_MSK                  0x07FFFFFFu /* GENMASK(27,0) */
#define RX_FIFO_WC_MSK                  0x01FFFFFFu /* GENMASK(24,0) */
#define RX_LAST                         0x80000000u
#define RX_LAST_BYTE_VALID_MSK          0x70000000u /* GENMASK(30,28) */
#define RX_LAST_BYTE_VALID_SHFT         28
#define TX_FIFO_DEPTH_MSK               0x003F0000u /* GENMASK(21,16) */
#define TX_FIFO_DEPTH_SHFT              16
#define RX_FIFO_DEPTH_MSK               0x003F0000u
#define RX_FIFO_DEPTH_SHFT              16
#define TX_FIFO_DEPTH_MSK_256           0x00FF0000u /* GENMASK(23,16) */
#define HW_VER_MAJOR_SHFT               28
#define HW_VER_MINOR_SHFT               16
/* UART FIFO-mode defaults (qcom_geni_serial.c) */
#define UART_RX_WM                      2u
#define UART_TX_WM                      2u
/* UART word/stop/parity config as programmed by qcom_geni_serial_set_termios()
 * for 8N1 with hardware (RTS/CTS) flow control: bits_per_char = 10,
 * TX_STOP_BIT_LEN_1 = 0, CTS not masked, no parity. */
#define UART_BITS_PER_CHAR              8u
#define UART_STOP_BIT_LEN_1             0u
#define UART_TRANS_CFG_8N1_AUTOFLOW     0x000u /* no TX_PAR_EN, no TX_CTS_MASK */
#define RX_STALE_CNT_VAL                160u   /* 10 * oversampling(16) */
#define UART_START_TX                   0x1u   /* UART M_CMD opcode */
#define UART_START_READ                 0x1u   /* UART S_CMD opcode */
#define UART_PARAM                      0x1u
#define BYTES_PER_FIFO_WORD             4u
#define GENI_SE_UART_PROTO              2u     /* enum geni_se_protocol_type */
#define QUP_HW_VER_3_10                 0x300A0000u

/* ============================ QCA / EDL / IBS ============================== */
#define EDL_PATCH_CMD_OPCODE            0xFC00u
#define EDL_PATCH_CMD_LEN               1u
#define EDL_PATCH_VER_REQ_CMD           0x19u
#define EDL_PATCH_TLV_REQ_CMD           0x1Eu
#define EDL_GET_BUILD_INFO_CMD          0x20u
#define EDL_GET_BID_REQ_CMD             0x23u
#define EDL_PATCH_CONFIG_CMD            0x28u
#define EDL_PATCH_CONFIG_DATA_SZ        5u
#define EDL_NVM_ACCESS_OPCODE           0xFC0Bu
#define EDL_NVM_ACCESS_SET_REQ_CMD      0x01u
#define EDL_WRITE_BD_ADDR_OPCODE        0xFC14u
#define QCA_DISABLE_LOGGING             0xFC17u  /* HCI command opcode */
#define QCA_DISABLE_LOGGING_SUB_OP      0x14u    /* its first parameter  */
#define MAX_SIZE_PER_TLV_SEGMENT        243u
#define HCI_OP_RESET                    0x0C03u
#define HCI_SET_BAUDRATE_OPCODE         0xFC48u
#define HCI_EV_COMMAND_COMPLETE         0x0Eu
#define HCI_EV_VENDOR                   0xFFu
#define HCI_EV_CMD_COMPLETE_MIN         5u
#define HCI_EV_VENDOR_MIN               6u
#define EDL_CMD_REQ_RES_EVT             0x00u
#define EDL_APP_VER_RES_EVT             0x02u
#define EDL_TVL_DNLD_RES_EVT            0x04u
#define EDL_CMD_EXE_STATUS_EVT          0x00u
#define EDL_SET_BAUDRATE_RSP_EVT        0x92u
#define EDL_NVM_ACCESS_CODE_EVT         0x0Bu
#define EDL_PATCH_CONFIG_RES_EVT        0x00u
#define TLV_TYPE_PATCH                  1u
#define TLV_TYPE_NVM                    2u
#define HCI_IBS_WAKE_IND                0xFDu
#define HCI_IBS_WAKE_ACK                0xFCu
#define HCI_IBS_SLEEP_IND               0xFEu
#define IBS_FLAG_TX                     0x80u
#define HCI_BAUDRATE_115200             0u
#define HCI_BAUDRATE_3200000            17u
#define BT_DEFAULT_BAUD                 115200u
#define BT_MAX_BAUD                     3200000u /* DT max-speed 0x30d400 */
#define BT_INIT_OVERSAMPLING            16u

/* Firmware: shipped in C:\Windows\System32\drivers by install_bt.ps1 */
#define FW_PATCH_NAME                   "hmtbtfw20.tlv"
#define FW_NVM_NAMES                    { "hmtnv20.b10f.bin", "hmtnv20.bin" }

/* ============================ Rings / limits =============================== */
/* An HCI frame is at most 4 + MaxAclTransferInSize wire bytes (+1 H4 type), so
 * a slot has to hold a full ACL: 1024 payload -> 1029 bytes. 2048 is the round
 * number above that; 32 slots keeps the three rings ~190 KB. */
#define RING_SLOTS                      32u
#define SLOT_MAX                        2048u
#define RX_SCRATCH                      4096u
#define ACL_HDR_LEN                     4u
#define EVENT_HDR_LEN                   2u
#define RX_REPOLL_MS                    2u
#define RX_WARM_IDLE_MS                 15u
#define RX_DEEP_IDLE_MS                 30u
#define RX_DISPLAY_OFF_MS               100u
#define RX_STALE_RESET_MS               120u

static const GUID kBtGuidConsoleDisplayState = {
    0x6FE69556u, 0x704Au, 0x47A0u, { 0x8Fu, 0x24u, 0xC2u, 0x8Du, 0x93u, 0x6Fu, 0xDAu, 0x47u }
};
#define INIT_WAIT_MS                    5000u
#define POLL_UNITS_PER_MS               32u   /* 32 MHz / oversampling 32 */

/* ============================ types ======================================== */
typedef struct _TB_SLOT {
    ULONG       Len;
    UCHAR       Type;      /* outbound: H4 type incl. IBS; inbound: reported type */
    BOOLEAN     Ibs;       /* outbound: IBS indication */
    BOOLEAN     Valid;
    UCHAR       Data[SLOT_MAX];
} TB_SLOT;

typedef struct _TB_RING {
    ULONG       Head, Tail, Count;
    BOOLEAN     Reset;       /* init path owns the SE; pump must stand down */
    BOOLEAN     InFlight;    /* an M_CMD is carrying bytes from Slots[Head]   */
    ULONG       InFlightBytes;
    KSPIN_LOCK  Lock;
    TB_SLOT     Slots[RING_SLOTS];
} TB_RING;

/* Parked READ_HCI IRPs. bthport keeps read requests outstanding and expects
 * them to complete when a packet arrives; answering with 0 bytes would spin it.
 * Each queue is protected by the Lock of its paired ring. */
#define IRPQ_SLOTS                      16u
typedef struct _TB_IRPQ {
    ULONG   Head, Tail, Count;
    PIRP    Irps[IRPQ_SLOTS];
} TB_IRPQ;

typedef struct _TB_DEVEXT {
    PDEVICE_OBJECT  Fdo;
    PDEVICE_OBJECT  Pdo;
    PDEVICE_OBJECT  LowerDevice;

    volatile PUCHAR Se;
    volatile PUCHAR Wrap;
    volatile PUCHAR Tlmm;
    volatile PUCHAR Gcc;
    ULONG           TxDepth, TxWidth, RxDepth;
    ULONG           ClkDiv;

    volatile ULONG  Started;
    volatile ULONG  ControllerReady;   /* EDL + patch + NVM + reset completed */
    volatile LONG   SeReconfig;        /* 1 while baud/SE is being reprogrammed */
    volatile LONG   Suspended;         /* 1 while device is in D1..D3 */
    volatile LONG   DisplayOff;        /* 1 while console display is off */
    PVOID           PowerCbReg;
    volatile LONG   StopThread;
    KEVENT          StopEvent;
    KEVENT          RxEvent;
    KEVENT          BringupDoneEvent;
    PVOID           ThreadObject;
    PVOID           BringupThread;

    ULONG           TxType;            /* H4 type of the currently queued M_CMD */
    volatile ULONG  RxWords;           /* 0 == RX FIFO was read empty           */
    volatile ULONG  RxIdleMs;
    volatile ULONG  RxRecoveries;

    TB_RING         TxRing;
    TB_RING         EventRing;
    TB_RING         AclRing;
    TB_IRPQ         EventIrpQ;     /* parked READ_HCI, guarded by EventRing.Lock */
    TB_IRPQ         AclIrpQ;       /* parked READ_HCI, guarded by AclRing.Lock   */
    volatile ULONG  IbsWakeup;
    volatile ULONG  IbsWakeAckSeen;
    volatile ULONG  IbsSleepIndSeen;

    ULONG           Baud;
    ULONG           SocId, ProductId, RomVer, PatchVer, BoardId;
    ULONG           LmpVersion, LmpSubversion, HciRevision;
    CHAR            BuildInfo[64];

    volatile ULONG  TxCount, RxCount, RxBytes, RxErrCount, IbsTxCount;
    volatile ULONG  EdlSegments, EdlNakCount;
    ULONG           IoLogLeft;   /* remaining IOCTLs to trace during bring-up */

    /* Diagnostics: fixed static buffers, flushed at PASSIVE_LEVEL only */
    KSPIN_LOCK      LogLock;
    ULONG           LogLen;
    char            LogBuf[8192];
    char            LogSnap[8192];
} TBDEVEXT, *PTBDEVEXT;

/* ============================ small helpers ================================ */
static VOID MemZero(VOID *dst, SIZE_T n) {
    UCHAR *p = (UCHAR *)dst;
    for (SIZE_T i = 0; i < n; i++) p[i] = 0;
}

static VOID MemCopy(VOID *dst, const VOID *src, SIZE_T n) {
    const UCHAR *s = (const UCHAR *)src;
    UCHAR *d = (UCHAR *)dst;
    for (SIZE_T i = 0; i < n; i++) d[i] = s[i];
}

static ULONG StrLenA(PCSTR s) {
    ULONG n = 0;
    while (s[n]) n++;
    return n;
}

static VOID LogAppendRaw(PTBDEVEXT dev, PCSTR s, ULONG len) {
    KIRQL irql = KeAcquireSpinLockRaiseToDpc(&dev->LogLock);
    ULONG avail = (ULONG)sizeof(dev->LogBuf) - dev->LogLen;
    if (len > avail) len = avail;
    for (ULONG i = 0; i < len; i++)
        dev->LogBuf[dev->LogLen++] = s[i];
    KeReleaseSpinLock(&dev->LogLock, irql);
}

static VOID LogStr(PTBDEVEXT dev, PCSTR s) {
    LogAppendRaw(dev, s, StrLenA(s));
}

static VOID LogHex64(PTBDEVEXT dev, ULONGLONG v, ULONG digits) {
    static const char hex[] = "0123456789ABCDEF";
    char buf[18];
    if (digits > 16) digits = 16;
    for (ULONG i = 0; i < digits; i++) {
        buf[digits - 1 - i] = hex[v & 0xF];
        v >>= 4;
    }
    LogAppendRaw(dev, buf, digits);
}

static VOID LogDec(PTBDEVEXT dev, ULONG v) {
    char buf[12];
    ULONG n = 0;
    if (v == 0) {
        buf[n++] = '0';
    } else {
        char tmp[12];
        ULONG t = 0;
        while (v > 0 && t < 12) {
            tmp[t++] = (char)('0' + (v % 10));
            v /= 10;
        }
        while (t > 0) buf[n++] = tmp[--t];
    }
    LogAppendRaw(dev, buf, n);
}

static VOID LogChar(PTBDEVEXT dev, char c) {
    LogAppendRaw(dev, &c, 1);
}

static VOID LogFlushToFile(PTBDEVEXT dev) {
    UNICODE_STRING path;
    OBJECT_ATTRIBUTES oa;
    IO_STATUS_BLOCK iosb;
    HANDLE h = NULL;
    ULONG len = 0;

    KIRQL irql = KeAcquireSpinLockRaiseToDpc(&dev->LogLock);
    len = dev->LogLen;
    if (len > sizeof(dev->LogSnap)) len = sizeof(dev->LogSnap);
    for (ULONG i = 0; i < len; i++) dev->LogSnap[i] = dev->LogBuf[i];
    KeReleaseSpinLock(&dev->LogLock, irql);

    if (len == 0) return;

    RtlInitUnicodeString(&path, L"\\SystemRoot\\tb710bt.log");
    InitObjAttr(&oa, &path, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE);
    MemZero(&iosb, sizeof(iosb));
    NTSTATUS st = ZwCreateFile(&h, GENERIC_WRITE | SYNCHRONIZE, &oa, &iosb, NULL,
                               FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ,
                               FILE_OVERWRITE_IF, FILE_SYNCHRONOUS_IO_NONALERT,
                               NULL, 0);
    if (NT_SUCCESS(st) && h != NULL) {
        MemZero(&iosb, sizeof(iosb));
        ZwWriteFile(h, NULL, NULL, NULL, &iosb, dev->LogSnap, len, NULL, NULL);
        ZwClose(h);
    }
}

/* Delay used only at PASSIVE_LEVEL.
 * shortcut: no KeStallExecutionProcessor - we never busy-wait at DISPATCH_LEVEL. */
static VOID SleepMs(ULONG ms) {
    LARGE_INTEGER iv;
    iv.QuadPart = -(LONGLONG)ms * 10000LL;
    KeDelayExecutionThread(KernelMode, FALSE, &iv);
}

static VOID LogBuildInfo(PTBDEVEXT dev, const UCHAR *data, ULONG avail) {
    /* data[0] = label length, label follows at data[1] */
    ULONG n = 0, i, j;
    if (avail < 2) return;
    n = data[0];
    if (n > 62) n = 62;
    if (n + 1 > avail) n = (avail > 1) ? avail - 1 : 0;
    j = 0;
    for (i = 1; i <= n; i++) {
        UCHAR c = data[i];
        if (c < 0x20u || c > 0x7Eu) c = '?';
        dev->BuildInfo[j++] = (CHAR)c;
    }
    dev->BuildInfo[j] = 0;
    LogStr(dev, "  build=\"");
    for (i = 0; i < j; i++) LogChar(dev, dev->BuildInfo[i]);
    LogStr(dev, "\"\r\n");
}

/* ============================ TLMM / pinmux ================================ */
static VOID TbTlmmWrite(PTBDEVEXT dev, ULONG gpio, ULONG reg, ULONG val) {
    volatile ULONG *base = (volatile ULONG *)(dev->Tlmm + TLMM_GPIO_BASE(gpio));
    WriteReg32(base + (reg >> 2), val);
}

static ULONG TbTlmmRead(PTBDEVEXT dev, ULONG gpio, ULONG reg) {
    volatile ULONG *base = (volatile ULONG *)(dev->Tlmm + TLMM_GPIO_BASE(gpio));
    return ReadReg32(base + (reg >> 2));
}

static BOOLEAN TbTlmmSetUartPin(PTBDEVEXT dev, ULONG gpio, BOOLEAN pullDown) {
    ULONG ctl = TbTlmmRead(dev, gpio, TLMM_GPIO_CTL);
    ULONG want = ctl;

    want &= ~(TLMM_MUX_MSK << TLMM_MUX_SHFT);
    want |= (MUX_QUP2_SE6 & TLMM_MUX_MSK) << TLMM_MUX_SHFT;   /* index 1 = qup2_se6 */
    want &= ~(TLMM_DRV_MSK << TLMM_DRV_SHFT);
    want |= (DRV_STRENGTH_2 & TLMM_DRV_MSK) << TLMM_DRV_SHFT; /* 2 mA, DT value 2 */
    want &= ~(TLMM_PULL_MSK << TLMM_PULL_SHFT);
    want |= (pullDown ? TLMM_PULL_DOWN_V : TLMM_PULL_UP_V) << TLMM_PULL_SHFT;
    want &= ~TLMM_OE;                                         /* SE drives the pad */

    TbTlmmWrite(dev, gpio, TLMM_GPIO_CTL, want);
    ULONG rd = TbTlmmRead(dev, gpio, TLMM_GPIO_CTL);
    LogStr(dev, "  gpio"); LogDec(dev, gpio);
    LogStr(dev, ": CTL 0x"); LogHex64(dev, ctl, 8);
    LogStr(dev, " -> 0x"); LogHex64(dev, rd, 8);
    LogStr(dev, " (want 0x"); LogHex64(dev, want, 8);
    LogStr(dev, " mux="); LogDec(dev, (rd >> TLMM_MUX_SHFT) & TLMM_MUX_MSK);
    LogStr(dev, " drv="); LogDec(dev, (rd >> TLMM_DRV_SHFT) & TLMM_DRV_MSK);
    LogStr(dev, " pull="); LogDec(dev, (rd >> TLMM_PULL_SHFT) & TLMM_PULL_MSK);
    LogStr(dev, ")\r\n");
    /* Self-check against the values we asked for; a mismatch means the write was
     * dropped (secure/register access blocked), which is fatal for bring-up. */
    return ((rd >> TLMM_MUX_SHFT) & TLMM_MUX_MSK) == MUX_QUP2_SE6 &&
           (((rd >> TLMM_DRV_SHFT) & TLMM_DRV_MSK) == DRV_STRENGTH_2) &&
           (((rd >> TLMM_PULL_SHFT) & TLMM_PULL_MSK) ==
            (pullDown ? TLMM_PULL_DOWN_V : TLMM_PULL_UP_V)) &&
           ((rd & TLMM_OE) == 0);
}

/* DTB truth: bt-enable-gpios = <&tlmm 17 0x00> with function "gpio",
 * drive-strength 16 mA, bias-disable, and the kernel pwrseq driver holds it
 * HIGH while the chip is powered (GPIOD_OUT_LOW then gpiod_set_value(..., 1)).
 * So this is a level, not a pulse: leaving it low powers the BT core off and no
 * UART traffic will ever appear.
 * shortcut: never released on stop - WCN7850 has no documented low-current
 * idle via BT_EN on this board, and WLAN shares the PMU rails. Revisit if
 * suspend/resume or power consumption becomes a requirement. */
static BOOLEAN TbTlmmDriveHigh(PTBDEVEXT dev, ULONG gpio, ULONG mA) {
    ULONG ctl = TbTlmmRead(dev, gpio, TLMM_GPIO_CTL);
    ULONG io = TbTlmmRead(dev, gpio, TLMM_GPIO_OUT);

    ULONG want = ctl;
    want &= ~(TLMM_MUX_MSK << TLMM_MUX_SHFT);          /* mux 0 = gpio */
    want &= ~(TLMM_DRV_MSK << TLMM_DRV_SHFT);
    want |= (DRV_STRENGTH_REGVAL(mA) & TLMM_DRV_MSK) << TLMM_DRV_SHFT;
    want &= ~(TLMM_PULL_MSK << TLMM_PULL_SHFT);        /* bias-disable */
    want |= TLMM_OE;                                   /* drive it */

    /* msm_gpio_direction_output(): drive LOW 50 ms to reset WCN7850 BT core,
     * then drive HIGH and hold HIGH. */
    TbTlmmWrite(dev, gpio, TLMM_GPIO_OUT, io & ~TLMM_IO_OUTPUT);
    TbTlmmWrite(dev, gpio, TLMM_GPIO_CTL, want);
    SleepMs(50);
    TbTlmmWrite(dev, gpio, TLMM_GPIO_OUT, (io & ~TLMM_IO_OUTPUT) | TLMM_IO_OUTPUT);
    TbTlmmWrite(dev, gpio, TLMM_GPIO_CTL, want);

    ULONG rdCtl = TbTlmmRead(dev, gpio, TLMM_GPIO_CTL);
    ULONG rdIo = TbTlmmRead(dev, gpio, TLMM_GPIO_OUT);
    LogStr(dev, "  gpio"); LogDec(dev, gpio); LogStr(dev, " EN: CTL=0x");
    LogHex64(dev, rdCtl, 8); LogStr(dev, " IO=0x"); LogHex64(dev, rdIo, 8);
    LogStr(dev, " (was CTL=0x"); LogHex64(dev, ctl, 8);
    LogStr(dev, " IO=0x"); LogHex64(dev, io, 8); LogStr(dev, ")\r\n");
    return (rdCtl & TLMM_OE) != 0 && (rdIo & TLMM_IO_OUTPUT) != 0;
}

static VOID TbTlmmPulseBtEn(PTBDEVEXT dev) {
    (VOID)TbTlmmDriveHigh(dev, GPIO_BT_EN, 16u);
}

/* ============================ GCC clocks =================================== */
static BOOLEAN TbGccSetFreq(PTBDEVEXT dev, ULONG cfgVal, ULONG mVal, ULONG nVal, ULONG dVal) {
    volatile ULONG *g = (volatile ULONG *)dev->Gcc;

    /* Vote GPLL0 + QUP2 AHB/core/SE6 clocks first */
    ULONG gpll = ReadReg32(g + (GCC_GPLL0_VOTE >> 2));
    WriteReg32(g + (GCC_GPLL0_VOTE >> 2), gpll | 1u);
    for (ULONG i = 0; i < 200000u; i++) {
        if ((ReadReg32(g + (GCC_GPLL0_MODE >> 2)) & 0xC0000000u) == 0xC0000000u)
            break;
    }
    ULONG bc = ReadReg32(g + (GCC_S6_BRANCH_CTL >> 2));
    WriteReg32(g + (GCC_S6_BRANCH_CTL >> 2), bc | GCC_QUP2_VOTE_ALL);
    KeMemoryBarrier();

    ULONG dfsr = ReadReg32(g + (GCC_S6_CMD_DFSR >> 2));
    ULONG cmd = ReadReg32(g + (GCC_S6_CMD_RCGR >> 2));
    WriteReg32(g + (GCC_S6_M >> 2), mVal);
    WriteReg32(g + (GCC_S6_N >> 2), nVal);
    WriteReg32(g + (GCC_S6_D >> 2), dVal);
    WriteReg32(g + (GCC_S6_CFG_RCGR >> 2), cfgVal);
    KeMemoryBarrier();

    /* set UPDATE (bit0) and poll until the RCG clears it */
    WriteReg32(g + (GCC_S6_CMD_RCGR >> 2), cmd | GCC_S6_RCG_UPDATE);
    BOOLEAN cleared = FALSE;
    for (ULONG i = 0; i < 200000u; i++) {
        if ((ReadReg32(g + (GCC_S6_CMD_RCGR >> 2)) & GCC_S6_RCG_UPDATE) == 0) {
            cleared = TRUE;
            break;
        }
    }
    if (!cleared) {
        WriteReg32(g + (GCC_S6_CMD_RCGR >> 2), 3u);
        for (ULONG i = 0; i < 200000u; i++) {
            if ((ReadReg32(g + (GCC_S6_CMD_RCGR >> 2)) & GCC_S6_RCG_UPDATE) == 0) {
                cleared = TRUE;
                break;
            }
        }
    }
    ULONG cfg = ReadReg32(g + (GCC_S6_CFG_RCGR >> 2));
    LogStr(dev, "  RCG cfg=0x"); LogHex64(dev, cfg, 8);
    LogStr(dev, " m=0x"); LogHex64(dev, ReadReg32(g + (GCC_S6_M >> 2)), 4);
    LogStr(dev, " n=0x"); LogHex64(dev, ReadReg32(g + (GCC_S6_N >> 2)), 4);
    LogStr(dev, " d=0x"); LogHex64(dev, ReadReg32(g + (GCC_S6_D >> 2)), 4);
    LogStr(dev, " dfsr=0x"); LogHex64(dev, dfsr, 8);
    LogStr(dev, " updateCleared="); LogStr(dev, cleared ? "yes" : "NO");
    LogStr(dev, "\r\n");

    BOOLEAN running = FALSE;
    ULONG halt = 0;
    for (ULONG i = 0; i < 200000u; i++) {
        halt = ReadReg32(g + (GCC_S6_HALT_STATUS >> 2));
        if ((halt & GCC_S6_HALT_BIT) == 0) {
            running = TRUE;
            break;
        }
    }
    LogStr(dev, "  branch ctl=0x"); LogHex64(dev, ReadReg32(g + (GCC_S6_BRANCH_CTL >> 2)), 8);
    LogStr(dev, " halt=0x"); LogHex64(dev, halt, 8);
    LogStr(dev, " running="); LogStr(dev, running ? "yes" : "NO");
    LogStr(dev, "\r\n");
    return cleared && running;
}

/* ============================ wrapper protocol switch ====================== */
static VOID TbWrapBypassWrite(PTBDEVEXT dev, ULONG reg, ULONG val) {
    volatile ULONG *w = (volatile ULONG *)dev->Wrap;
    WriteReg32(w + (reg >> 2), val);
}

static VOID TbWrapToggleBypass(PTBDEVEXT dev) {
    /* geni_se_wrapper_toggle_bypass(): bypass the SE firmware write path, then
     * let it run, then bypass again - required around direct wrapper writes. */
    TbWrapBypassWrite(dev, WRAP_QPROG_WRITE_SEQ_START, FW_SEQ_START);
    TbWrapBypassWrite(dev, WRAP_QPROG_WRITE_SEQ_START, FW_SEQ_BYPASS);
    TbWrapBypassWrite(dev, WRAP_QPROG_WRITE_SEQ_START, 0);
    TbWrapBypassWrite(dev, WRAP_QPROG_WRITE_SEQ_START, FW_SEQ_START);
    TbWrapBypassWrite(dev, WRAP_QPROG_WRITE_SEQ_START, FW_SEQ_BYPASS);
    TbWrapBypassWrite(dev, WRAP_QPROG_WRITE_SEQ_START, 0);
}

static VOID TbWrapWriteSeqStart(PTBDEVEXT dev) {
    volatile ULONG *w = (volatile ULONG *)dev->Wrap;
    WriteReg32(w + (WRAP_QPROG_WRITE_SEQ_START >> 2), FW_SEQ_START);
    BOOLEAN done = FALSE;
    ULONG st = 0;
    for (ULONG i = 0; i < 400u; i++) {           /* 500 ms in 1.25 ms steps */
        SleepMs(1);                             /* caller is PASSIVE_LEVEL */
        st = ReadReg32(w + (WRAP_QPROG_WRITE_SEQ_STATUS >> 2));
        if (st & FW_SEQ_DONE_ST) { done = TRUE; break; }
    }
    LogStr(dev, "  QPROG write-seq status=0x"); LogHex64(dev, st, 8);
    LogStr(dev, " done="); LogStr(dev, done ? "yes" : "NO");
    LogStr(dev, "\r\n");
    SleepMs(1);
    WriteReg32(w + (WRAP_QPROG_WRITE_SEQ_STATUS >> 2), 0);
}

/* geni_se_wrapper_select_protocol(GENI_SE_UART) for QUPv3 SE firmware. */
static BOOLEAN TbWrapSelectUart(PTBDEVEXT dev) {
    volatile ULONG *w = (volatile ULONG *)dev->Wrap;
    ULONG hwver = ReadReg32(w + (WRAP_QUP_HW_VER_REG >> 2));
    ULONG seFw = ReadReg32((volatile ULONG *)(dev->Se + SE_GENI_FW_REVISION_RO));
    ULONG seProto = (seFw & FW_REV_PROTOCOL_MSK) >> FW_REV_PROTOCOL_SHFT;
    ULONG ifDis = ReadReg32((volatile ULONG *)(dev->Se + SE_GENI_IF_DISABLE_RO));
    LogStr(dev, "  wrapper hwver=0x"); LogHex64(dev, hwver, 8);
    LogStr(dev, " se_fw=0x"); LogHex64(dev, seFw, 8);
    LogStr(dev, " se_proto="); LogDec(dev, seProto);
    LogStr(dev, " if_dis=0x"); LogHex64(dev, ifDis, 8);
    LogStr(dev, "\r\n");
    if (seProto == GENI_SE_UART_PROTO)
        return TRUE;

    ULONG off = SE_OFF(SE_IDX);
    ULONG selOff = WRAP_SE_SELECT(off);
    ULONG ctrlOff = WRAP_SE_CTRL(off);

    ULONG proto = ReadReg32(w + (WRAP_QPROG_PROTOCOL >> 2)) & PROTO_MASK;
    ULONG rev   = ReadReg32(w + (WRAP_QPROG_REVISION >> 2));
    LogStr(dev, "  qprog_rev=0x"); LogHex64(dev, rev, 8);
    LogStr(dev, " proto="); LogDec(dev, proto);
    LogStr(dev, " se_ctrl=0x"); LogHex64(dev, ReadReg32(w + (ctrlOff >> 2)), 8);
    LogStr(dev, "\r\n");

    ULONG origSel = ReadReg32(w + (selOff >> 2));
    ULONG origCtl = ReadReg32(w + (ctrlOff >> 2));

    if (proto != GENI_SE_UART_PROTO) {
        /* bypass FW, select UART */
        WriteReg32(w + (ctrlOff >> 2), SE_PROTOCOL_BYPASS | SE_CTRL_WRITE_BYPASS);
        ULONG sel = origSel & ~PROTO_MASK;
        sel |= GENI_SE_UART_PROTO & PROTO_MASK;
        WriteReg32(w + (selOff >> 2), sel);
        TbWrapToggleBypass(dev);
        TbWrapWriteSeqStart(dev);
        /* restore */
        WriteReg32(w + (selOff >> 2), origSel);
        WriteReg32(w + (ctrlOff >> 2), origCtl);
        proto = ReadReg32(w + (WRAP_QPROG_PROTOCOL >> 2)) & PROTO_MASK;
    }

    /* geni_se_wrapper_select_protocol: bypass the SE clock control, write the
     * secondary sequencer clock config for UART mode, restore, then start the
     * write sequence twice (once for ctrl, once for the clock cfg). */
    ULONG selCtrl = SE_CLK_SW_BYPASS;
    WriteReg32(w + (ctrlOff >> 2), selCtrl);
    WriteReg32(w + (WRAP_S_CLK_CTRL_CFG(off) >> 2), SE_CLK_SW_BYPASS);
    WriteReg32(w + (WRAP_S_CLK_DIV_CFG(off) >> 2),
               S_CLK_DIV_FW_SEL_BMSB | S_CLK_DIV_CTL_SEL_SW | S_CLK_DIV_FW_ALT_B);
    WriteReg32(w + (ctrlOff >> 2), origCtl);
    WriteReg32(w + (WRAP_S_CLK_CTRL_CFG(off) >> 2), origCtl);

    /* QUPV3_SE_CLK_CFG(se, NULL, se_clk_hw->clocks, 1) */
    ULONG divReg = (1u << 16) | ((SE_IDX % 2u) << 1) | (SE_CLK_SEL(SE_IDX) << 2);
    WriteReg32(w + (WRAP_SE_CLK_SEL >> 2), divReg);
    ULONG clkDiv = ReadReg32(w + (WRAP_SE_CLK_SEL >> 2));

    /* ctrl / div bypass toggles + two write-sequence runs */
    WriteReg32(w + (ctrlOff >> 2), FW_CTRL_BYPASS);
    WriteReg32(w + (WRAP_S_CLK_CTRL_CFG(off) >> 2), FW_CTRL_BYPASS);
    WriteReg32(w + (WRAP_S_CLK_DIV_CFG(off) >> 2), FW_CTRL_BYPASS);
    TbWrapWriteSeqStart(dev);
    WriteReg32(w + (ctrlOff >> 2), 0);
    WriteReg32(w + (WRAP_S_CLK_CTRL_CFG(off) >> 2), 0);
    WriteReg32(w + (WRAP_S_CLK_DIV_CFG(off) >> 2), 0);
    WriteReg32(w + (ctrlOff >> 2), origCtl);
    WriteReg32(w + (WRAP_S_CLK_CTRL_CFG(off) >> 2), origCtl);
    WriteReg32(w + (WRAP_S_CLK_DIV_CFG(off) >> 2), origCtl);

    proto = ReadReg32(w + (WRAP_QPROG_PROTOCOL >> 2)) & PROTO_MASK;
    seProto = (ReadReg32((volatile ULONG *)(dev->Se + SE_GENI_FW_REVISION_RO)) &
               FW_REV_PROTOCOL_MSK) >> FW_REV_PROTOCOL_SHFT;
    LogStr(dev, "  after switch: wrapper proto="); LogDec(dev, proto);
    LogStr(dev, " se fw proto="); LogDec(dev, seProto);
    LogStr(dev, " se_clk_div=0x"); LogHex64(dev, clkDiv, 8);
    LogStr(dev, " (wrote 0x"); LogHex64(dev, divReg, 8); LogStr(dev, ")\r\n");
    return proto == GENI_SE_UART_PROTO || seProto == GENI_SE_UART_PROTO;
}

/* ============================ GENI SE init ================================= */
/* Forward declarations (the SE helpers call each other). */
static VOID TbSeRxCancel(PTBDEVEXT dev);
static BOOLEAN TbSeStartRx(PTBDEVEXT dev);
static VOID SeR(PTBDEVEXT dev, ULONG reg, ULONG val) {
    WriteReg32((volatile ULONG *)(dev->Se + reg), val);
}
static ULONG SeW(PTBDEVEXT dev, ULONG reg) {
    return ReadReg32((volatile ULONG *)(dev->Se + reg));
}

static VOID TbSeIrqClear(PTBDEVEXT dev) {
    SeR(dev, SE_GENI_M_IRQ_CLEAR, M_GENI_M_IRQ_ALL);
    SeR(dev, SE_GENI_S_IRQ_CLEAR, M_GENI_S_IRQ_ALL);
    SeR(dev, SE_DMA_TX_IRQ_CLR, DMA_TX_ALL);
    SeR(dev, SE_DMA_RX_IRQ_CLR, DMA_RX_ALL);
}

/* qcom_geni_serial_abort_rx(): write S_GENI_CMD_ABORT, poll until that bit
 * self-clears, clear S_CMD_DONE/S_CMD_ABORT irq bits, then FORCE_DEFAULT. */
static VOID TbSeAbortRx(PTBDEVEXT dev) {
    SeR(dev, SE_GENI_S_CMD_CTRL_REG, S_GENI_CMD_ABORT);
    for (ULONG i = 0; i < 20000u; i++)
        if ((SeW(dev, SE_GENI_S_CMD_CTRL_REG) & S_GENI_CMD_ABORT) == 0) break;
    SeR(dev, SE_GENI_S_IRQ_CLEAR, S_CMD_DONE_EN | S_CMD_ABORT_EN);
    SeR(dev, SE_GENI_FORCE_DEFAULT_REG, FORCE_DEFAULT);
    SeR(dev, SE_DMA_RX_FSM_RST, RESET_RX_BM_MSK);
    for (ULONG i = 0; i < 20000u; i++) {
        if (SeW(dev, SE_DMA_RX_IRQ_STAT) & RESET_RX_BM_MSK) {
            SeR(dev, SE_DMA_RX_IRQ_CLR, RESET_RX_BM_MSK);
            break;
        }
    }
    SeR(dev, SE_GENI_S_IRQ_CLEAR, M_GENI_S_IRQ_ALL);
    SeR(dev, SE_GENI_M_IRQ_CLEAR, M_GENI_M_IRQ_ALL);
}

static VOID TbSeAbortTx(PTBDEVEXT dev) {
    SeR(dev, SE_GENI_M_CMD_CTRL_REG, M_GENI_CMD_ABORT);
    for (ULONG i = 0; i < 20000u; i++)
        if ((SeW(dev, SE_GENI_M_CMD_CTRL_REG) & M_GENI_CMD_ABORT) == 0) break;
    SeR(dev, SE_GENI_M_IRQ_CLEAR, M_CMD_DONE_EN | M_CMD_ABORT_EN);
    SeR(dev, SE_GENI_FORCE_DEFAULT_REG, FORCE_DEFAULT);
    SeR(dev, SE_DMA_TX_FSM_RST, RESET_TX_BM_MSK);
    for (ULONG i = 0; i < 20000u; i++) {
        if (SeW(dev, SE_DMA_TX_IRQ_STAT) & RESET_TX_BM_MSK) {
            SeR(dev, SE_DMA_TX_IRQ_CLR, RESET_TX_BM_MSK);
            break;
        }
    }
    SeR(dev, SE_GENI_M_IRQ_CLEAR, M_GENI_M_IRQ_ALL);
    SeR(dev, SE_GENI_S_IRQ_CLEAR, M_GENI_S_IRQ_ALL);
}

static VOID TbSeSetDiv(PTBDEVEXT dev, ULONG div) {
    ULONG ser = SER_CLK_EN | ((div & 0xFFFu) << CLK_DIV_SHFT);
    SeR(dev, SE_GENI_SER_M_CLK_CFG, ser);
    SeR(dev, SE_GENI_SER_S_CLK_CFG, ser);
    dev->ClkDiv = div;
}

/* UART-specific GENI registers (offsets verified in qcom_geni_serial.c) */
#define SE_UART_TX_TRANS_CFG            0x25cu
#define SE_UART_TX_WORD_LEN             0x268u
#define SE_UART_TX_STOP_BIT_LEN         0x26cu
#define SE_UART_TX_TRANS_LEN            0x270u
#define SE_UART_RX_TRANS_CFG            0x280u
#define SE_UART_RX_WORD_LEN             0x28cu
#define SE_UART_RX_STALE_CNT            0x294u
#define SE_UART_TX_PARITY_CFG           0x2a4u
#define SE_UART_RX_PARITY_CFG           0x2a8u
#define SE_UART_MANUAL_RFR              0x2acu

static VOID TbSeUartConfig(PTBDEVEXT dev) {
    SeR(dev, SE_UART_MANUAL_RFR, 0u);
    SeR(dev, SE_UART_LOOPBACK_CFG, 0u);
    SeR(dev, SE_UART_TX_TRANS_CFG, UART_TRANS_CFG_8N1_AUTOFLOW);
    SeR(dev, SE_UART_TX_PARITY_CFG, 0u);
    SeR(dev, SE_UART_RX_TRANS_CFG, UART_TRANS_CFG_8N1_AUTOFLOW);
    SeR(dev, SE_UART_RX_PARITY_CFG, 0u);
    SeR(dev, SE_UART_TX_WORD_LEN, UART_BITS_PER_CHAR);
    SeR(dev, SE_UART_RX_WORD_LEN, UART_BITS_PER_CHAR);
    SeR(dev, SE_UART_TX_STOP_BIT_LEN, UART_STOP_BIT_LEN_1);
    SeR(dev, SE_UART_RX_STALE_CNT, RX_STALE_CNT_VAL);
}

static BOOLEAN TbSeInit(PTBDEVEXT dev, ULONG clk_hz, ULONG baud, ULONG oversampling, BOOLEAN first) {
    ULONG div = clk_hz / (baud * oversampling);
    if (div == 0) div = 1;
    if (div > 4095) div = 4095;

    TbSeAbortRx(dev);
    TbSeAbortTx(dev);

    /* geni_se_resources_init(UART) */
    SeR(dev, SE_GSI_EVENT_EN, 0);
    SeR(dev, SE_IRQ_EN, 0);
    TbSeIrqClear(dev);
    SeR(dev, SE_GENI_CGC_CTRL, SeW(dev, SE_GENI_CGC_CTRL) | DEFAULT_CGC_EN);
    SeR(dev, SE_DMA_GENERAL_CFG, SeW(dev, SE_DMA_GENERAL_CFG) | 0x0Fu);
    SeR(dev, SE_GENI_OUTPUT_CTRL, 0x7Fu);
    SeR(dev, SE_GENI_FORCE_DEFAULT_REG, FORCE_DEFAULT);
    SeR(dev, SE_GENI_DMA_MODE_EN, 0);
    SeR(dev, SE_GENI_CLK_SEL, 0);
    KeMemoryBarrier();

    /* serial_msm_geni: 8 bits/char packed into 32-bit FIFO words */
    ULONG fifoWord = 32u;
    ULONG hwver = ReadReg32((volatile ULONG *)(dev->Wrap + WRAP_QUP_HW_VER_REG));
    ULONG major = (hwver >> HW_VER_MAJOR_SHFT) & 0xFu;
    ULONG minor = (hwver >> HW_VER_MINOR_SHFT) & 0xFFFu;
    ULONG hw0 = SeW(dev, SE_HW_PARAM_0);
    ULONG hw1 = SeW(dev, SE_HW_PARAM_1);
    ULONG rxDepth = (hw1 & RX_FIFO_DEPTH_MSK) >> RX_FIFO_DEPTH_SHFT;
    ULONG txDepth;
    if ((major == 3 && minor >= 10) || major > 3 || (major == 2 && minor >= 5) || major >= 3) {
        txDepth = (hw0 & TX_FIFO_DEPTH_MSK_256) >> TX_FIFO_DEPTH_SHFT;
        rxDepth = (hw1 & TX_FIFO_DEPTH_MSK_256) >> RX_FIFO_DEPTH_SHFT;
    } else {
        txDepth = (hw0 & TX_FIFO_DEPTH_MSK) >> TX_FIFO_DEPTH_SHFT;
    }
    ULONG txWidth = (hw0 >> 24) & 0x3Fu;
    if (txWidth == 0) txWidth = fifoWord;
    if (rxDepth == 0) rxDepth = 16;
    if (txDepth == 0) txDepth = 16;

    dev->RxDepth = rxDepth;
    dev->TxDepth = txDepth;
    dev->TxWidth = txWidth;

    SeR(dev, SE_GENI_TX_PACKING_CFG0, PACKING_4X8_LSB_CFG0);
    SeR(dev, SE_GENI_TX_PACKING_CFG1, PACKING_4X8_LSB_CFG1);
    SeR(dev, SE_GENI_RX_PACKING_CFG0, PACKING_4X8_LSB_CFG0);
    SeR(dev, SE_GENI_RX_PACKING_CFG1, PACKING_4X8_LSB_CFG1);
    SeR(dev, SE_GENI_BYTE_GRAN, 0u);

    /* geni_se_init(): RX watermark + RX RFR watermark */
    SeR(dev, SE_GENI_RX_WATERMARK_REG, UART_RX_WM);
    SeR(dev, SE_GENI_RX_RFR_WATERMARK_REG, (rxDepth > 4u) ? (rxDepth - 2u) : 2u);
    SeR(dev, SE_GENI_TX_WATERMARK_REG, UART_TX_WM);

    TbSeUartConfig(dev);
    TbSeSetDiv(dev, div);
    /* Enable status bits for polling while keeping GIC SE_IRQ_EN = 0 */
    SeR(dev, SE_GENI_M_IRQ_EN, 0x0000003Fu);
    SeR(dev, SE_GENI_S_IRQ_EN, 0x0C00003Fu);
    KeMemoryBarrier();

    /* Discard any stale RX bytes the bootloader/UEFI left in the FIFO. */
    ULONG rxStatus = SeW(dev, SE_GENI_RX_FIFO_STATUS);
    ULONG rxWords = rxStatus & RX_FIFO_WC_MSK;
    if (rxWords > 0) {
        volatile ULONG *fifo = (volatile ULONG *)(dev->Se + SE_GENI_RX_FIFOn);
        for (ULONG i = 0; i < rxWords; i++) (VOID)ReadReg32(fifo);
        TbSeRxCancel(dev);
        TbSeIrqClear(dev);
    }
    TbSeIrqClear(dev);

    dev->Baud = baud;
    LogStr(dev, "  SE6 init "); LogStr(dev, first ? "115200" : "3200000");
    LogStr(dev, ": div="); LogDec(dev, div);
    LogStr(dev, " hwver=0x"); LogHex64(dev, hwver, 8);
    LogStr(dev, " txDepth="); LogDec(dev, txDepth);
    LogStr(dev, " txWidth="); LogDec(dev, txWidth);
    LogStr(dev, " rxDepth="); LogDec(dev, rxDepth);
    LogStr(dev, " SER_M=0x"); LogHex64(dev, SeW(dev, SE_GENI_SER_M_CLK_CFG), 8);
    LogStr(dev, " SER_S=0x"); LogHex64(dev, SeW(dev, SE_GENI_SER_S_CLK_CFG), 8);
    LogStr(dev, " DMA=0x"); LogHex64(dev, SeW(dev, SE_GENI_DMA_MODE_EN), 8);
    LogStr(dev, " fwProto="); LogDec(dev, (SeW(dev, SE_GENI_FW_REVISION_RO) & FW_REV_PROTOCOL_MSK) >> FW_REV_PROTOCOL_SHFT);
    LogStr(dev, " rxStatus=0x"); LogHex64(dev, rxStatus, 8);
    LogStr(dev, "\r\n");

    return TRUE;
}

/* ============================ FIFO TX ====================================== */
static ULONG TbSeTxAvail(PTBDEVEXT dev) {
    ULONG wc = ReadReg32((volatile ULONG *)(dev->Se + SE_GENI_TX_FIFO_STATUS)) & TX_FIFO_WC_MSK;
    if (wc >= dev->TxDepth) return 0;
    return dev->TxDepth - wc - 2u;
}

/* Wire bytes = [H4 type byte][payload]. Queue up to that many bytes into the
 * TX FIFO and start one UART_START_TX M_CMD. Returns the number of wire bytes
 * handed to the hardware. */
static UCHAR gTxScratch[SLOT_MAX + BYTES_PER_FIFO_WORD];

static ULONG TbSeStartTx(PTBDEVEXT dev, ULONG h4Type, const UCHAR *data, ULONG len) {
    ULONG wire = len + 1u;
    if (wire > sizeof(gTxScratch)) return 0;
    gTxScratch[0] = (UCHAR)h4Type;
    for (ULONG i = 0; i < len; i++) gTxScratch[1 + i] = data[i];

    ULONG count = (wire + BYTES_PER_FIFO_WORD - 1u) / BYTES_PER_FIFO_WORD;
    ULONG limit = (dev->TxDepth > 4u) ? (dev->TxDepth - 2u) : 4u;

    /* qcom_geni_serial_setup_tx(): clear M IRQs, set SE_UART_TX_TRANS_LEN and
     * start M_CMD0 = UART_START_TX BEFORE pushing words into SE_GENI_TX_FIFOn. */
    SeR(dev, SE_GENI_M_IRQ_CLEAR, M_GENI_M_IRQ_ALL);
    WriteReg32((volatile ULONG *)(dev->Se + SE_UART_TX_TRANS_LEN), wire);
    WriteReg32((volatile ULONG *)(dev->Se + SE_GENI_M_CMD0), (UART_START_TX << M_OPCODE_SHFT));
    KeMemoryBarrier();

    /* TX_FIFO writes are 4-byte words; zero-fill the tail of the last word */
    for (ULONG i = 0; i < count; i++) {
        ULONG spins = 0;
        while ((SeW(dev, SE_GENI_TX_FIFO_STATUS) & TX_FIFO_WC_MSK) >= limit) {
            if (++spins > 500000u) return i * BYTES_PER_FIFO_WORD;
            if ((spins & 0x3FFu) == 0) SleepMs(1);
        }
        ULONG v = 0;
        for (ULONG j = 0; j < BYTES_PER_FIFO_WORD; j++) {
            ULONG k = i * BYTES_PER_FIFO_WORD + j;
            if (k < wire) v |= ((ULONG)gTxScratch[k]) << (8u * j);
        }
        WriteReg32((volatile ULONG *)(dev->Se + SE_GENI_TX_FIFOn), v);
    }
    KeMemoryBarrier();
    __atomic_add_fetch(&dev->TxCount, 1, __ATOMIC_RELAXED);
    return wire;
}

/* Send one packed H4 frame (payload only; the type byte is added by us) at
 * PASSIVE_LEVEL for the init path. */
static NTSTATUS TbSeSend(PTBDEVEXT dev, UCHAR h4Type, const UCHAR *data, ULONG len, ULONG timeoutMs) {
    KIRQL irql = KeAcquireSpinLockRaiseToDpc(&dev->TxRing.Lock);
    if (dev->TxRing.InFlight || dev->TxRing.Reset) {
        KeReleaseSpinLock(&dev->TxRing.Lock, irql);
        return STATUS_UNSUCCESSFUL;
    }
    dev->TxRing.Reset = TRUE;
    KeMemoryBarrier();
    KeReleaseSpinLock(&dev->TxRing.Lock, irql);

    dev->TxType = h4Type;
    ULONG sent = TbSeStartTx(dev, h4Type, data, len);
    if (sent < len + 1u) {
        /* init frames are <=245 B, so the TX FIFO must hold them all */
        irql = KeAcquireSpinLockRaiseToDpc(&dev->TxRing.Lock);
        dev->TxRing.Reset = FALSE;
        KeMemoryBarrier();
        KeReleaseSpinLock(&dev->TxRing.Lock, irql);
        return STATUS_BUFFER_OVERFLOW;
    }

    BOOLEAN done = FALSE;
    /* At 3.2 Mbaud a 250 B TLV segment finishes on the wire in ~0.78 ms.
     * Spin briefly in 25 us steps before sleeping so the 1,152-segment boot
     * download does not stall a full OS clock tick on every packet. */
    if (dev->Baud >= 1000000u) {
        for (ULONG us = 0; us < 1250u && __atomic_load_n(&dev->StopThread, __ATOMIC_ACQUIRE) == 0; us += 25u) {
            ULONG st = SeW(dev, SE_GENI_M_IRQ_STATUS);
            if (st & (M_CMD_DONE_EN | M_ERROR_BITS)) {
                SeR(dev, SE_GENI_M_IRQ_CLEAR, st);
                done = (st & M_CMD_DONE_EN) != 0;
                break;
            }
            KeStallExecutionProcessor(25u);
        }
    }
    ULONG waited = 0;
    while (!done && waited <= timeoutMs && __atomic_load_n(&dev->StopThread, __ATOMIC_ACQUIRE) == 0) {
        ULONG st = SeW(dev, SE_GENI_M_IRQ_STATUS);
        if (st & (M_CMD_DONE_EN | M_ERROR_BITS)) {
            SeR(dev, SE_GENI_M_IRQ_CLEAR, st);
            done = (st & M_CMD_DONE_EN) != 0;
            break;
        }
        SleepMs(1);
        waited++;
    }
    if (!done) {
        TbSeAbortTx(dev);
        SeR(dev, SE_GENI_M_IRQ_CLEAR, M_GENI_M_IRQ_ALL);
    }
    KeMemoryBarrier();
    irql = KeAcquireSpinLockRaiseToDpc(&dev->TxRing.Lock);
    dev->TxRing.Reset = FALSE;
    KeMemoryBarrier();
    KeReleaseSpinLock(&dev->TxRing.Lock, irql);
    return done ? STATUS_SUCCESS : STATUS_TIMEOUT;
}

/* ============================ FIFO RX ====================================== */
static BOOLEAN TbSeStartRx(PTBDEVEXT dev) {
    ULONG fifoStatus = SeW(dev, SE_GENI_RX_FIFO_STATUS);
    ULONG rxWords = fifoStatus & RX_FIFO_WC_MSK;

    if (fifoStatus & RX_LAST) {
        ULONG lastValid = (fifoStatus & RX_LAST_BYTE_VALID_MSK) >> RX_LAST_BYTE_VALID_SHFT;
        ULONG lastLen = (lastValid == 0) ? BYTES_PER_FIFO_WORD : lastValid;
        ULONG bytes = BYTES_PER_FIFO_WORD * (rxWords - 1u) + lastLen;
        ULONG space = (dev->RxDepth * BYTES_PER_FIFO_WORD) - bytes;
        if (space < BYTES_PER_FIFO_WORD) {
            /* RX FIFO full: drain it from the ring side instead of restarting */
            dev->RxWords = rxWords;
            return TRUE;
        }
        /* No room left for a full FIFO load - the data is already in the FIFO,
         * just report it (the caller drains and re-arms). */
        (void)space;
        dev->RxWords = rxWords;
        return TRUE;
    }

    if (rxWords != 0) {
        dev->RxWords = rxWords;
        return TRUE;
    }

    /* qcom_geni_serial_start_rx_fifo(): geni_se_setup_s_cmd(UART_START_READ, 0)
     * - read-modify-write of S_CMD0 keeping the params field.
     * S_CMD_CTRL_REG is NOT written (bit0 there is DISABLE). */
    if ((SeW(dev, SE_GENI_STATUS) & S_STATUS_CMD_ACTIVE) == 0) {
        ULONG sCmd0 = SeW(dev, SE_GENI_S_CMD0);
        sCmd0 &= ~(0x1Fu << S_OPCODE_SHFT);
        sCmd0 |= (UART_START_READ << S_OPCODE_SHFT);
        WriteReg32((volatile ULONG *)(dev->Se + SE_GENI_S_CMD0), sCmd0);
        KeMemoryBarrier();
    }
    dev->RxWords = 0;
    return FALSE;
}

static NTSTATUS TbSeReadRx(PTBDEVEXT dev, UCHAR *buf, ULONG cap, ULONG *outLen) {
    ULONG rxStatus = SeW(dev, SE_GENI_RX_FIFO_STATUS);
    ULONG rxWords = rxStatus & RX_FIFO_WC_MSK;
    ULONG total, count, lastLen;

    *outLen = 0;
    if (rxWords == 0) return STATUS_UNSUCCESSFUL;
    dev->RxWords = rxWords;

    if (rxStatus & RX_LAST) {
        lastLen = (rxStatus & RX_LAST_BYTE_VALID_MSK) >> RX_LAST_BYTE_VALID_SHFT;
        if (lastLen == 0) lastLen = BYTES_PER_FIFO_WORD;
        total = BYTES_PER_FIFO_WORD * (rxWords - 1u) + lastLen;
        count = rxWords;
    } else {
        total = rxWords * BYTES_PER_FIFO_WORD;
        count = rxWords;
    }
    if (total > cap) total = cap;

    ULONG got = 0;
    volatile ULONG *fifo = (volatile ULONG *)(dev->Se + SE_GENI_RX_FIFOn);
    for (ULONG i = 0; i < count && got < total; i++) {
        ULONG v = ReadReg32(fifo);
        for (ULONG j = 0; j < BYTES_PER_FIFO_WORD && got < total; j++)
            buf[got++] = (UCHAR)((v >> (8u * j)) & 0xFFu);
    }

    /* qcom_geni_serial_handle_rx_fifo(): clear the S IRQ status we consumed.
     * S_CMD_DONE / S_CMD_FAILURE means the RX command finished - the next
     * TbSeStartRx() call re-arms it. Only abort on real errors. */
    ULONG sStatus = SeW(dev, SE_GENI_S_IRQ_STATUS);
    SeR(dev, SE_GENI_S_IRQ_CLEAR, sStatus);
    if (sStatus & (S_CMD_FAILURE_EN | S_CMD_ABORT_EN | S_CMD_OVERRUN_EN | S_ILLEGAL_CMD_EN | S_RX_FIFO_WR_ERR_EN)) {
        __atomic_add_fetch(&dev->RxErrCount, 1, __ATOMIC_RELAXED);
        TbSeAbortRx(dev);
    }
    KeMemoryBarrier();
    __atomic_add_fetch(&dev->RxBytes, got, __ATOMIC_RELAXED);
    *outLen = got;
    return STATUS_SUCCESS;
}

/* geni_se_cancel_s_cmd() + irq clear; abort + FSM reset if cancel times out. */
static VOID TbSeRxCancel(PTBDEVEXT dev) {
    SeR(dev, SE_GENI_S_CMD_CTRL_REG, S_GENI_CMD_CANCEL);
    BOOLEAN cancelled = FALSE;
    for (ULONG i = 0; i < 20000u; i++) {
        ULONG st = SeW(dev, SE_GENI_S_IRQ_STATUS);
        if (st & S_CMD_CANCEL_EN) { cancelled = TRUE; break; }
        if ((SeW(dev, SE_GENI_STATUS) & S_STATUS_CMD_ACTIVE) == 0) { cancelled = TRUE; break; }
    }
    SeR(dev, SE_GENI_S_IRQ_CLEAR, M_GENI_S_IRQ_ALL);
    if (!cancelled) TbSeAbortRx(dev);
}

/* ============================ rings ======================================== */
static VOID TbRingInit(TB_RING *r) {
    KeInitializeSpinLock(&r->Lock);
    r->Head = r->Tail = r->Count = 0;
    r->Reset = FALSE;
    r->InFlight = FALSE;
    r->InFlightBytes = 0;
}

static VOID TbRingReset(TB_RING *r) {
    KIRQL irql = KeAcquireSpinLockRaiseToDpc(&r->Lock);
    r->Head = r->Tail = r->Count = 0;
    r->InFlight = FALSE;
    r->InFlightBytes = 0;
    r->Reset = FALSE;
    KeMemoryBarrier();
    KeReleaseSpinLock(&r->Lock, irql);
}

static VOID TbRingPushLocked(TB_RING *r, UCHAR type, const UCHAR *data, ULONG len, BOOLEAN ibs) {
    if (len > SLOT_MAX) return;
    if (r->Count >= RING_SLOTS) {
        /* oldest slot dropped - RX overflow is a bug, log it upstream */
        r->Head = (r->Head + 1u) % RING_SLOTS;
        r->Count--;
    }
    TB_SLOT *s = &r->Slots[r->Tail];
    s->Len = len;
    s->Type = type;
    s->Ibs = ibs;
    for (ULONG i = 0; i < len; i++) s->Data[i] = data[i];
    s->Valid = TRUE;
    r->Tail = (r->Tail + 1u) % RING_SLOTS;
    r->Count++;
    KeMemoryBarrier();
}

static VOID TbRingPush(TB_RING *r, UCHAR type, const UCHAR *data, ULONG len, BOOLEAN ibs) {
    KIRQL irql = KeAcquireSpinLockRaiseToDpc(&r->Lock);
    TbRingPushLocked(r, type, data, len, ibs);
    KeReleaseSpinLock(&r->Lock, irql);
}

/* Pop with the caller already holding the lock (DISPATCH_LEVEL from IOCTL). */
static BOOLEAN TbRingPopLocked(TB_RING *r, UCHAR *type, UCHAR *data, ULONG cap, ULONG *outLen) {
    if (r->Count == 0) return FALSE;
    TB_SLOT *s = &r->Slots[r->Head];
    ULONG n = s->Len;
    if (n > cap) n = cap;
    for (ULONG i = 0; i < n; i++) data[i] = s->Data[i];
    *type = s->Type;
    *outLen = n;
    s->Valid = FALSE;
    r->Head = (r->Head + 1u) % RING_SLOTS;
    r->Count--;
    return TRUE;
}

/* ============================ parked read IRPs ============================= */
/* Caller holds the paired ring's spin lock. */
static BOOLEAN TbIrpQueuePush(TB_IRPQ *q, PIRP Irp) {
    if (q->Count >= IRPQ_SLOTS) return FALSE;
    q->Irps[q->Tail] = Irp;
    q->Tail = (q->Tail + 1u) % IRPQ_SLOTS;
    q->Count++;
    return TRUE;
}

static PIRP TbIrpQueuePop(TB_IRPQ *q) {
    if (q->Count == 0) return NULL;
    PIRP irp = q->Irps[q->Head];
    q->Head = (q->Head + 1u) % IRPQ_SLOTS;
    q->Count--;
    return irp;
}

static BOOLEAN TbIrpQueueRemove(TB_IRPQ *q, PIRP Irp) {
    ULONG w = 0;
    BOOLEAN found = FALSE;
    for (ULONG i = 0; i < q->Count; i++) {
        PIRP c = q->Irps[(q->Head + i) % IRPQ_SLOTS];
        if (c == Irp && !found) { found = TRUE; continue; }
        q->Irps[(q->Head + w) % IRPQ_SLOTS] = c;
        w++;
    }
    if (found) { q->Count = w; q->Tail = w % IRPQ_SLOTS; }
    return found;
}

/* Write one packet into a parked READ_HCI IRP and complete it. METHOD_NEITHER
 * means Irp->UserBuffer is bthport's buffer, still valid until completion. */
static VOID TbCompleteReadIrp(PIRP Irp, UCHAR pktType, const UCHAR *pkt, ULONG pktLen) {
    PIO_STACK_LOCATION sp = IoGetCurrentIrpStackLocation(Irp);
    ULONG outLen = sp->Parameters.DeviceIoControl.OutputBufferLength;
    BTHX_HCI_READ_WRITE_CONTEXT *out = (BTHX_HCI_READ_WRITE_CONTEXT *)Irp->UserBuffer;
    ULONG need = FIELD_OFFSET(BTHX_HCI_READ_WRITE_CONTEXT, Data) + pktLen;
    if (out == NULL || outLen < need) {
        Irp->IoStatus.Status = STATUS_BUFFER_TOO_SMALL;
        Irp->IoStatus.Information = 0;
    } else {
        out->Type = pktType;
        out->DataLen = pktLen;
        for (ULONG i = 0; i < pktLen; i++) out->Data[i] = pkt[i];
        Irp->IoStatus.Status = STATUS_SUCCESS;
        Irp->IoStatus.Information = need;
    }
    IofCompleteRequest(Irp, IO_NO_INCREMENT);
}

/* Deliver an inbound packet: a parked IRP wins, otherwise buffer it in the ring.
 * Completion happens outside the lock (IofCompleteRequest must not run at DISPATCH). */
static VOID TbDeliverRx(PTBDEVEXT dev, TB_RING *ring, TB_IRPQ *q,
                        UCHAR pktType, const UCHAR *pkt, ULONG pktLen) {
    /* While bring-up is still running, EDL/CC events belong to our internal
     * waiters (TbWaitAnyEvent), not to bthport's parked reads. */
    if (__atomic_load_n(&dev->ControllerReady, __ATOMIC_ACQUIRE) == 0u) {
        TbRingPush(ring, pktType, pkt, pktLen, FALSE);
        return;
    }
    PIRP irp = NULL;
    KIRQL irql = KeAcquireSpinLockRaiseToDpc(&ring->Lock);
    while (q->Count > 0u) {
        PIRP cand = TbIrpQueuePop(q);
        if (IoSetCancelRoutine(cand, NULL) != NULL) { irp = cand; break; }
    }
    if (irp == NULL) TbRingPushLocked(ring, pktType, pkt, pktLen, FALSE);
    KeReleaseSpinLock(&ring->Lock, irql);
    if (irp) TbCompleteReadIrp(irp, pktType, pkt, pktLen);
}

/* Cancel routine: the I/O manager already removed the routine, so we own the
 * IRP and must always complete it, queued or not. */
static VOID TbbtCancelIrp(PDEVICE_OBJECT DevObj, PIRP Irp) {
    IoReleaseCancelSpinLock(Irp->CancelIrql);
    PTBDEVEXT dev = DevObj ? (PTBDEVEXT)DevObj->DeviceExtension : NULL;
    if (dev) {
        KIRQL irql = KeAcquireSpinLockRaiseToDpc(&dev->EventRing.Lock);
        (void)TbIrpQueueRemove(&dev->EventIrpQ, Irp);
        KeReleaseSpinLock(&dev->EventRing.Lock, irql);
        irql = KeAcquireSpinLockRaiseToDpc(&dev->AclRing.Lock);
        (void)TbIrpQueueRemove(&dev->AclIrpQ, Irp);
        KeReleaseSpinLock(&dev->AclRing.Lock, irql);
    }
    Irp->IoStatus.Status = STATUS_CANCELLED;
    Irp->IoStatus.Information = 0;
    IofCompleteRequest(Irp, IO_NO_INCREMENT);
}

/* Cancel every parked IRP (teardown). Mirrors the reference driver's drain. */
static VOID TbbtDrainIrpQueue(TB_RING *ring, TB_IRPQ *q) {
    for (;;) {
        KIRQL irql = KeAcquireSpinLockRaiseToDpc(&ring->Lock);
        PIRP irp = TbIrpQueuePop(q);
        if (irp != NULL && IoSetCancelRoutine(irp, NULL) == NULL) irp = NULL;
        KeReleaseSpinLock(&ring->Lock, irql);
        if (irp == NULL) { if (q->Count == 0u) break; continue; }
        irp->IoStatus.Status = STATUS_CANCELLED;
        irp->IoStatus.Information = 0;
        IofCompleteRequest(irp, IO_NO_INCREMENT);
    }
}

/* ============================ H4 framing (RX) ============================== */
/* Length of everything after the H4 type byte (HCI header + parameters), i.e.
 * the same hlen + lsize the Linux h4_recv_pkt table uses. Returns 0 when the
 * header/length field is not fully buffered yet, 0xFFFFFFFF for a bad type. */
static ULONG H4BodyLen(ULONG h4Type, const UCHAR *hdr, ULONG avail) {
    switch (h4Type) {
    case HCI_PKT_ACL:
        if (avail < ACL_HDR_LEN) return 0;             /* header incomplete */
        return ACL_HDR_LEN + (ULONG)(hdr[2] | ((ULONG)hdr[3] << 8));
    case HCI_PKT_SCO:
        if (avail < 3u) return 0;
        return 3u + (ULONG)hdr[2];
    case HCI_PKT_EVENT:
        if (avail < EVENT_HDR_LEN) return 0;
        return EVENT_HDR_LEN + (ULONG)hdr[1];
    case HCI_PKT_ISO:
        if (avail < 4u) return 0;
        return 4u + (ULONG)((hdr[2] | ((ULONG)hdr[3] << 8)) & 0x0FFFu);
    default:
        return 0xFFFFFFFFu;                             /* frame error */
    }
}

static VOID TbIbsSend(PTBDEVEXT dev, UCHAR ibsType);

/* Consume complete H4 frames out of buf[0..*pLen), leaving any partial frame
 * in place. Pushes the payload (H4 type byte stripped) to the right ring. */
static VOID TbRxClassify(PTBDEVEXT dev, UCHAR *buf, ULONG *pLen) {
    while (*pLen > 0) {
        ULONG h4 = buf[0];
        ULONG frame;

        if (h4 == HCI_IBS_WAKE_IND || h4 == HCI_IBS_WAKE_ACK || h4 == HCI_IBS_SLEEP_IND) {
            /* shortcut: IBS is handled in-band by this driver only - we never
             * sleep the UART (no 32 kHz sleep clock ownership), and bthport has
             * no BTHX concept for the 1-byte indications, so they are consumed
             * here instead of being reported upward. */
            frame = 1u;
            if (*pLen < frame) return;
            if (h4 == HCI_IBS_WAKE_IND) {
                __atomic_add_fetch(&dev->IbsWakeAckSeen, 1, __ATOMIC_RELAXED);
                __atomic_store_n(&dev->IbsWakeup, 1, __ATOMIC_RELEASE);
                TbIbsSend(dev, HCI_IBS_WAKE_ACK);     /* host answers the wake */
            } else if (h4 == HCI_IBS_WAKE_ACK) {
                __atomic_add_fetch(&dev->IbsSleepIndSeen, 1, __ATOMIC_RELAXED);
            } else {
                __atomic_add_fetch(&dev->IbsTxCount, 1, __ATOMIC_RELAXED);
            }
        } else {
            ULONG body = H4BodyLen(h4, buf + 1, *pLen - 1u);
            if (body == 0) return;               /* header incomplete: poll more */
            frame = body + 1u;
            if (body == 0xFFFFFFFFu || frame > SLOT_MAX) {
                __atomic_add_fetch(&dev->RxErrCount, 1, __ATOMIC_RELAXED);
                LogStr(dev, "[TBBT] RX framing error type=0x");
                LogHex64(dev, h4, 2);
                LogStr(dev, " body="); LogDec(dev, body);
                LogStr(dev, " buffered="); LogDec(dev, *pLen);
                LogStr(dev, "\r\n");
                *pLen = 0;
                return;
            }
            if (*pLen < frame) return;           /* body incomplete: poll more */

            if (h4 == HCI_PKT_EVENT) {
                /* payload handed to bthport = everything after the H4 type byte,
                 * i.e. [event code][param len][params...] */
                ULONG payloadLen = frame - 1u;
                const UCHAR *p = buf + 1;      /* p[0] = event code */
                /* Always report as type Event (0x04): BthMini only ever requests
                 * Event or ACL, so a vendor event (code 0x01) must come back as
                 * Event or bthport would drop it. */
                TbDeliverRx(dev, &dev->EventRing, &dev->EventIrpQ, HCI_PKT_EVENT, p, payloadLen);
                __atomic_add_fetch(&dev->RxCount, 1, __ATOMIC_RELAXED);
                if (p[0] == HCI_EV_COMMAND_COMPLETE && payloadLen >= 5u) {
                    ULONG op = (ULONG)(p[3] | ((ULONG)p[4] << 8));
                    /* Reset CC: p[2]=num, p[3..4]=op, p[5]=status, p[6..7]=LMP ver,
                     * p[8..9]=LMP subver, p[10..11]=HCI rev */
                    if (op == HCI_OP_RESET && payloadLen >= 12u) {
                        dev->LmpVersion    = (ULONG)(p[6] | ((ULONG)p[7] << 8));
                        dev->LmpSubversion = (ULONG)(p[8] | ((ULONG)p[9] << 8));
                        dev->HciRevision   = (ULONG)(p[10] | ((ULONG)p[11] << 8));
                        LogStr(dev, "[TBBT] HCI_Reset status="); LogDec(dev, p[5]);
                        LogStr(dev, " LMP=0x"); LogHex64(dev, dev->LmpVersion, 4);
                        LogStr(dev, " LMPsub=0x"); LogHex64(dev, dev->LmpSubversion, 4);
                        LogStr(dev, " HCI_rev=0x"); LogHex64(dev, dev->HciRevision, 4);
                        LogStr(dev, "\r\n");
                        LogFlushToFile(dev);
                    } else if (op == HCI_SET_BAUDRATE_OPCODE && payloadLen >= 7u) {
                        LogStr(dev, "[TBBT] baudrate CC status="); LogDec(dev, p[5]);
                        LogStr(dev, " val="); LogDec(dev, p[6]);
                        LogStr(dev, "\r\n");
                        LogFlushToFile(dev);
                    }
                }
            } else if (h4 == HCI_PKT_ACL) {
                TbDeliverRx(dev, &dev->AclRing, &dev->AclIrpQ, HCI_PKT_ACL, buf + 1, frame - 1u);
                __atomic_add_fetch(&dev->RxCount, 1, __ATOMIC_RELAXED);
            } else if (h4 == HCI_PKT_SCO) {
                /* shortcut: no SCO support - dropped (same limitation as s23/s23bthx) */
                __atomic_add_fetch(&dev->RxErrCount, 1, __ATOMIC_RELAXED);
            } else if (h4 == HCI_PKT_ISO) {
                __atomic_add_fetch(&dev->RxErrCount, 1, __ATOMIC_RELAXED);
            } else {
                __atomic_add_fetch(&dev->RxErrCount, 1, __ATOMIC_RELAXED);
            }
        }

        KeMemoryBarrier();
        KeSetEvent(&dev->RxEvent, IO_NO_INCREMENT, FALSE);

        ULONG remain = *pLen - frame;
        for (ULONG i = 0; i < remain; i++) buf[i] = buf[i + frame];
        *pLen = remain;
    }
}

/* ============================ TX pump (from RX thread) ===================== */
/* Only this PASSIVE_LEVEL thread ever touches the SE registers, so TX is
 * serialized with RX. Init uses TbSeSend() instead (it holds TxRing.Reset). */
static BOOLEAN TbTxPump(PTBDEVEXT dev) {
    BOOLEAN didWork = FALSE;
    for (;;) {
        KIRQL irql = KeAcquireSpinLockRaiseToDpc(&dev->TxRing.Lock);
        if (__atomic_load_n(&dev->ControllerReady, __ATOMIC_ACQUIRE) == 0u ||
            dev->TxRing.Reset || dev->TxRing.Count == 0) {
            KeReleaseSpinLock(&dev->TxRing.Lock, irql);
            return didWork;
        }
        didWork = TRUE;

        TB_SLOT *head = &dev->TxRing.Slots[dev->TxRing.Head];

        /* Retire the previous M_CMD before queueing more bytes. */
        if (dev->TxRing.InFlight) {
            ULONG pendingBytes = dev->TxRing.InFlightBytes;   /* wire bytes */
            ULONG budget = dev->TxDepth + pendingBytes / BYTES_PER_FIFO_WORD + 8u;
            KeReleaseSpinLock(&dev->TxRing.Lock, irql);

            BOOLEAN done = FALSE;
            ULONG st = 0;
            for (ULONG round = 0; round < budget; round++) {
                st = SeW(dev, SE_GENI_M_IRQ_STATUS);
                if (st & (M_CMD_DONE_EN | M_ERROR_BITS)) { done = TRUE; break; }
                SleepMs(1);
            }

            irql = KeAcquireSpinLockRaiseToDpc(&dev->TxRing.Lock);
            SeR(dev, SE_GENI_M_IRQ_CLEAR, st | M_GENI_M_IRQ_ALL);
            BOOLEAN ok = done && ((st & M_ERROR_BITS) == 0);
            dev->TxRing.InFlight = FALSE;

            if (!ok) {
                /* Controller dead / command aborted: drop the slot rather than
                 * spin forever on it. */
                __atomic_add_fetch(&dev->RxErrCount, 1, __ATOMIC_RELAXED);
                head->Valid = FALSE;
                dev->TxRing.Head = (dev->TxRing.Head + 1u) % RING_SLOTS;
                dev->TxRing.Count--;
                KeMemoryBarrier();
                KeReleaseSpinLock(&dev->TxRing.Lock, irql);
                TbSeAbortTx(dev);
                return didWork;
            }

            /* InFlightBytes counts the H4 type byte, head->Len does not. */
            ULONG consumed = (pendingBytes > 0u) ? (pendingBytes - 1u) : 0u;
            if (consumed >= head->Len) {
                head->Valid = FALSE;
                dev->TxRing.Head = (dev->TxRing.Head + 1u) % RING_SLOTS;
                dev->TxRing.Count--;
            } else {
                for (ULONG i = 0; i < head->Len - consumed; i++) head->Data[i] = head->Data[i + consumed];
                head->Len -= consumed;
            }
            KeMemoryBarrier();
            KeReleaseSpinLock(&dev->TxRing.Lock, irql);
            continue;
        }

        /* Start a new command for the head slot (bounded by TX FIFO space). */
        ULONG avail = TbSeTxAvail(dev);
        if (avail == 0) {
            KeReleaseSpinLock(&dev->TxRing.Lock, irql);
            SleepMs(1);
            continue;
        }
        ULONG copy = head->Len;

        dev->TxType = head->Type;
        dev->TxRing.InFlight = TRUE;
        dev->TxRing.InFlightBytes = copy;
        KeMemoryBarrier();
        KeReleaseSpinLock(&dev->TxRing.Lock, irql);

        ULONG sent = TbSeStartTx(dev, head->Type, head->Data, copy);
        KeMemoryBarrier();

        irql = KeAcquireSpinLockRaiseToDpc(&dev->TxRing.Lock);
        dev->TxRing.InFlightBytes = sent;
        KeMemoryBarrier();
        KeReleaseSpinLock(&dev->TxRing.Lock, irql);
        SleepMs(1);
    }
}

/* ============================ RX polling thread ============================ */
static UCHAR gRxScratch[RX_SCRATCH + BYTES_PER_FIFO_WORD];

static BOOLEAN TbTxPump(PTBDEVEXT dev);

static NTSTATUS TbDisplayStateCb(LPCGUID SettingGuid, PVOID Value, ULONG ValueLength, PVOID Context) {
    (void)SettingGuid;
    PTBDEVEXT dev = (PTBDEVEXT)Context;
    if (dev && Value && ValueLength >= sizeof(ULONG)) {
        LONG off = (*(const ULONG *)Value == 0u) ? 1 : 0;
        if (__atomic_exchange_n(&dev->DisplayOff, off, __ATOMIC_ACQ_REL) != off) {
            KeSetEvent(&dev->RxEvent, IO_NO_INCREMENT, FALSE);
        }
    }
    return STATUS_SUCCESS;
}

/* Toggle 0.5 ms OS timer resolution only while UART BT RX/TX is actively busy so
 * A2DP streaming stays glitch-free with display off without burning idle power. */
static VOID TbSetHighResTimer(BOOLEAN *active, BOOLEAN enable) {
    if (*active == enable) return;
    (VOID)ExSetTimerResolution(5000u, enable);
    *active = enable;
}

/* shortcut: polling thread instead of the GIC SPI 493 level interrupt. */
static VOID TbRxThread(PVOID Context) {
    PTBDEVEXT dev = (PTBDEVEXT)Context;
    ULONG rxPacked = 0;
    ULONG statMs = 0;
    ULONG lastRx = 0, lastTx = 0, lastErr = 0;
    BOOLEAN timerResActive = FALSE;
    PVOID waitObjs[2] = { &dev->StopEvent, &dev->RxEvent };

    LogFlushToFile(dev);

    while (__atomic_load_n(&dev->StopThread, __ATOMIC_ACQUIRE) == 0) {
        LONG susp = __atomic_load_n(&dev->Suspended, __ATOMIC_ACQUIRE);
        if (susp != 0) {
            TbSetHighResTimer(&timerResActive, FALSE);
            rxPacked = 0;
            KeClearEvent(&dev->RxEvent);
            if (__atomic_load_n(&dev->StopThread, __ATOMIC_ACQUIRE) != 0) break;
            if (__atomic_load_n(&dev->Suspended, __ATOMIC_ACQUIRE) != 0) {
                /* Device is in D2/D3: block indefinitely with 0 timer wakeups until resume/stop. */
                KeWaitForMultipleObjects(2u, waitObjs, WaitAny, Executive, KernelMode, FALSE, NULL, NULL);
            }
            continue;
        }
        if (__atomic_load_n(&dev->SeReconfig, __ATOMIC_ACQUIRE) != 0) {
            TbSetHighResTimer(&timerResActive, TRUE);
            LARGE_INTEGER iv;
            iv.QuadPart = -(LONGLONG)RX_REPOLL_MS * 10000LL;
            KeWaitForSingleObject(&dev->StopEvent, Executive, KernelMode, FALSE, &iv);
            continue;
        }

        KeClearEvent(&dev->RxEvent);
        if (TbTxPump(dev)) {
            dev->RxIdleMs = 0;
        }

        BOOLEAN rxActive = FALSE;
        {
            ULONG buffered = rxPacked;
            ULONG got = 0;
            ULONG cap = (ULONG)sizeof(gRxScratch) - rxPacked;

            /* Arms the RX sequencer when idle and reports FIFO words. Safe to
             * call with a partial frame already in gRxScratch: it then collects
             * the remainder (RX_LAST path) without discarding anything. */
            TbSeStartRx(dev);

            if (dev->RxWords != 0) {
                NTSTATUS st = TbSeReadRx(dev, gRxScratch + rxPacked, cap, &got);
                if (NT_SUCCESS(st) && got > 0) {
                    rxPacked += got;
                    buffered = rxPacked;
                    dev->RxIdleMs = 0;
                    rxActive = TRUE;
                } else if (rxPacked == 0) {
                    buffered = 0;
                }
                dev->RxWords = 0;
            }

            if (buffered > 0) {
                ULONG len = rxPacked;
                TbRxClassify(dev, gRxScratch, &len);
                rxPacked = len;
                if (rxPacked == 0) dev->RxIdleMs = 0;
            }
        }

        ULONG pollMs;
        if (rxActive || rxPacked > 0 || dev->TxRing.Count > 0 ||
            __atomic_load_n(&dev->ControllerReady, __ATOMIC_ACQUIRE) == 0u ||
            dev->RxIdleMs < 200u) {
            pollMs = RX_REPOLL_MS;
            TbSetHighResTimer(&timerResActive, TRUE);
        } else if (__atomic_load_n(&dev->DisplayOff, __ATOMIC_ACQUIRE) != 0) {
            pollMs = RX_DISPLAY_OFF_MS;
            TbSetHighResTimer(&timerResActive, FALSE);
        } else if (dev->RxIdleMs < 2000u) {
            pollMs = RX_WARM_IDLE_MS;
            TbSetHighResTimer(&timerResActive, FALSE);
        } else {
            pollMs = RX_DEEP_IDLE_MS;
            TbSetHighResTimer(&timerResActive, FALSE);
        }
        if (!rxActive) {
            ULONG nextIdle = dev->RxIdleMs + pollMs;
            dev->RxIdleMs = (nextIdle > 60000u) ? 60000u : nextIdle;
        }

        /* Flush steady-state stats only when counters actually moved (avoids idle disk writes). */
        statMs += pollMs;
        if (__atomic_load_n(&dev->ControllerReady, __ATOMIC_ACQUIRE) != 0u && statMs >= 30000u) {
            statMs = 0;
            ULONG curRx = dev->RxCount, curTx = dev->TxCount, curErr = dev->RxErrCount;
            if (curRx != lastRx || curTx != lastTx || curErr != lastErr) {
                lastRx = curRx; lastTx = curTx; lastErr = curErr;
                LogStr(dev, "[TBBT] rx="); LogDec(dev, curRx);
                LogStr(dev, " bytes="); LogDec(dev, dev->RxBytes);
                LogStr(dev, " tx="); LogDec(dev, curTx);
                LogStr(dev, " err="); LogDec(dev, curErr);
                LogStr(dev, " ibsTx="); LogDec(dev, dev->IbsTxCount);
                LogStr(dev, " ready="); LogDec(dev, dev->ControllerReady);
                LogStr(dev, "\r\n");
                LogFlushToFile(dev);
            }
        }

        LARGE_INTEGER iv;
        iv.QuadPart = -(LONGLONG)pollMs * 10000LL;
        KeWaitForMultipleObjects(2u, waitObjs, WaitAny, Executive, KernelMode, FALSE, &iv, NULL);
    }

    TbSetHighResTimer(&timerResActive, FALSE);
    TbSeRxCancel(dev);
    LogStr(dev, "[TBBT] RX thread stopping: rx="); LogDec(dev, dev->RxCount);
    LogStr(dev, " tx="); LogDec(dev, dev->TxCount);
    LogStr(dev, " err="); LogDec(dev, dev->RxErrCount);
    LogStr(dev, "\r\n");
    LogFlushToFile(dev);
    PsTerminateSystemThread(STATUS_SUCCESS);
}

/* ============================ EDL / firmware =============================== */
static ULONG TbReadBe32(const UCHAR *p) {
    return ((ULONG)p[0] << 24) | ((ULONG)p[1] << 16) | ((ULONG)p[2] << 8) | (ULONG)p[3];
}

/* Open a file from System32\drivers and read it into a pool buffer.
 * shortcut: ZwCreateFile on \??\C:\Windows\System32\drivers\... - no device
 * object, no IRP; same pattern tb710wcn uses for its log. */
static NTSTATUS TbLoadFile(PCSTR name, PUCHAR *outBuf, ULONG *outLen) {
    UNICODE_STRING path;
    OBJECT_ATTRIBUTES oa;
    IO_STATUS_BLOCK iosb;
    HANDLE h = NULL;
    NTSTATUS st;

    *outBuf = NULL;
    *outLen = 0;

    ULONG plen = 128 + StrLenA(name);
    PWSTR wbuf = (PWSTR)ExAllocatePoolWithTag(NonPagedPoolNx, plen * sizeof(WCHAR), TBB_POOL_TAG);
    if (!wbuf) return STATUS_INSUFFICIENT_RESOURCES;

    static const char prefix[] = "\\??\\C:\\Windows\\System32\\drivers\\";
    ULONG k = 0;
    for (ULONG i = 0; prefix[i]; i++) wbuf[k++] = (WCHAR)prefix[i];
    for (ULONG i = 0; name[i]; i++) wbuf[k++] = (WCHAR)name[i];
    wbuf[k] = 0;

    path.Buffer = wbuf;
    path.Length = (USHORT)(k * sizeof(WCHAR));
    path.MaximumLength = (USHORT)(plen * sizeof(WCHAR));

    InitObjAttr(&oa, &path, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE);
    MemZero(&iosb, sizeof(iosb));
    st = ZwCreateFile(&h, GENERIC_READ | SYNCHRONIZE, &oa, &iosb, NULL,
                      FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ | FILE_SHARE_WRITE,
                      FILE_OPEN, FILE_SYNCHRONOUS_IO_NONALERT | FILE_SEQUENTIAL_ONLY,
                      NULL, 0);
    if (!NT_SUCCESS(st)) {
        ExFreePoolWithTag(wbuf, TBB_POOL_TAG);
        return st;
    }

    /* Read the whole file in 4 KiB chunks into one growing buffer. */
    ULONG cap = 8192, size = 0;
    PUCHAR buf = (PUCHAR)ExAllocatePoolWithTag(NonPagedPoolNx, cap, TBB_POOL_TAG);
    PUCHAR chunk = (PUCHAR)ExAllocatePoolWithTag(NonPagedPoolNx, 4096, TBB_POOL_TAG);
    if (!buf || !chunk) {
        ZwClose(h);
        ExFreePoolWithTag(wbuf, TBB_POOL_TAG);
        if (buf) ExFreePoolWithTag(buf, TBB_POOL_TAG);
        if (chunk) ExFreePoolWithTag(chunk, TBB_POOL_TAG);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    for (;;) {
        MemZero(&iosb, sizeof(iosb));
        NTSTATUS rst = ZwReadFile(h, NULL, NULL, NULL, &iosb, chunk, 4096, NULL, NULL);
        if (rst == STATUS_END_OF_FILE) break;
        ULONG n = (ULONG)iosb.Information;
        if (!NT_SUCCESS(rst) || n == 0) break;
        if (size + n > cap) {
            ULONG newCap = cap * 2;
            PUCHAR nb = (PUCHAR)ExAllocatePoolWithTag(NonPagedPoolNx, newCap, TBB_POOL_TAG);
            if (!nb) break;
            MemCopy(nb, buf, size);
            ExFreePoolWithTag(buf, TBB_POOL_TAG);
            buf = nb;
            cap = newCap;
        }
        MemCopy(buf + size, chunk, n);
        size += n;
        if (n < 4096) break;
    }
    ZwClose(h);
    ExFreePoolWithTag(wbuf, TBB_POOL_TAG);
    ExFreePoolWithTag(chunk, TBB_POOL_TAG);

    if (size == 0) {
        ExFreePoolWithTag(buf, TBB_POOL_TAG);
        return STATUS_UNSUCCESSFUL;
    }
    *outBuf = buf;
    *outLen = size;
    return STATUS_SUCCESS;
}

static VOID TbFree(PVOID p) {
    ExFreePoolWithTag(p, TBB_POOL_TAG);
}

/* Wait for one inbound event payload: payload[0]=event code, payload[1]=param
 * length, payload[2..]=parameters (same layout as a Linux skb, type byte out). */
static BOOLEAN TbWaitAnyEvent(PTBDEVEXT dev, UCHAR *payload, ULONG cap, ULONG *outLen, ULONG timeoutMs) {
    ULONG waited = 0;
    while (waited < timeoutMs && __atomic_load_n(&dev->StopThread, __ATOMIC_ACQUIRE) == 0) {
        BOOLEAN got = FALSE;
        ULONG len = 0;
        UCHAR type = 0;
        KIRQL irql = KeAcquireSpinLockRaiseToDpc(&dev->EventRing.Lock);
        got = TbRingPopLocked(&dev->EventRing, &type, payload, cap, &len);
        KeReleaseSpinLock(&dev->EventRing.Lock, irql);
        if (got) {
            *outLen = len;
            return TRUE;
        }
        SleepMs(1);
        waited++;
    }
    return FALSE;
}

/* Wait for the Command Complete (event code 0x04) of `opcode`. Events that are
 * not that CC are drained, matching Linux's hci_request behaviour where
 * unrelated events go to their own handlers rather than blocking the command.
 * Payload layout: [evt][plen][num_cmds][op_lo][op_hi][status]... */
static BOOLEAN TbWaitCmdComplete(PTBDEVEXT dev, USHORT opcode, ULONG timeoutMs, UCHAR *outStatus) {
    UCHAR payload[64];
    ULONG waited = 0;
    while (waited < timeoutMs && __atomic_load_n(&dev->StopThread, __ATOMIC_ACQUIRE) == 0) {
        ULONG len = 0;
        if (TbWaitAnyEvent(dev, payload, sizeof(payload), &len, 10u)) {
            if (len >= 6u && payload[0] == HCI_EV_COMMAND_COMPLETE &&
                (USHORT)(payload[3] | ((ULONG)payload[4] << 8)) == opcode) {
                *outStatus = payload[5];
                return TRUE;
            }
            continue;
        }
        waited += 10u;
    }
    return FALSE;
}

/* Locate an EDL event header (cresp=0x00, rtype=want) inside an event payload.
 * WCN7850 answers vendor commands with a VSE, but some QCA parts answer with a
 * command-complete carrying the same 2-byte header - scan for the pair instead
 * of assuming a fixed offset. */
static BOOLEAN TbFindEdlHdr(const UCHAR *payload, ULONG len, UCHAR want, ULONG *off) {
    ULONG start = (len > 2u) ? 2u : 0u;   /* skip [evt][plen] when present */
    for (ULONG i = start; i + 1u < len; i++) {
        if (payload[i] == EDL_CMD_REQ_RES_EVT && payload[i + 1u] == want) {
            *off = i;
            return TRUE;
        }
    }
    return FALSE;
}

/* Send a QTI vendor command (opcode 0xFC00) and wait for the matching EDL event.
 * Returns the payload (event code + params) and its length. */
static NTSTATUS TbEdlCommandEx(PTBDEVEXT dev, USHORT opcode, const UCHAR *cmd, ULONG cmdLen,
                               ULONG rtype, ULONG timeoutMs, UCHAR *resp, ULONG respCap,
                               ULONG *respLen, ULONG *hdrOff) {
    UCHAR frame[MAX_SIZE_PER_TLV_SEGMENT + 8];   /* >= 3 + 245 = 248 B */
    if (3u + cmdLen > sizeof(frame)) return STATUS_INVALID_PARAMETER;
    frame[0] = (UCHAR)(opcode & 0xFFu);
    frame[1] = (UCHAR)(opcode >> 8);
    frame[2] = (UCHAR)cmdLen;
    for (ULONG i = 0; i < cmdLen; i++) frame[3 + i] = cmd[i];

    NTSTATUS st = TbSeSend(dev, HCI_PKT_COMMAND, frame, 3u + cmdLen, 3000u);
    if (!NT_SUCCESS(st)) {
        LogStr(dev, "  TbSeSend fail op=0x"); LogHex64(dev, opcode, 4);
        LogStr(dev, " st=0x"); LogHex64(dev, (ULONG)st, 8);
        LogStr(dev, " ios=0x"); LogHex64(dev, SeW(dev, SE_GENI_IOS), 8);
        LogStr(dev, " m_irq=0x"); LogHex64(dev, SeW(dev, SE_GENI_M_IRQ_STATUS), 8);
        LogStr(dev, " stat=0x"); LogHex64(dev, SeW(dev, SE_GENI_STATUS), 8);
        LogStr(dev, "\r\n");
        return st;
    }

    /* Late events from earlier commands (the 0xFC48 baudrate CC, a response to
     * a segment we no longer wait on) must not be mistaken for this command's
     * answer: drop them and keep waiting, like hci_cmd_sync does. */
    ULONG waited = 0;
    while (waited < timeoutMs) {
        ULONG len = 0;
        if (!TbWaitAnyEvent(dev, resp, respCap, &len, 10u)) { waited += 10u; continue; }
        waited += 1u;
        if (rtype == 0xFFFFFFFFu) {          /* any event will do */
            *respLen = len;
            if (hdrOff) *hdrOff = 0;
            return STATUS_SUCCESS;
        }
        ULONG off = 0;
        if (TbFindEdlHdr(resp, len, (UCHAR)rtype, &off)) {
            *respLen = len;
            if (hdrOff) *hdrOff = off;
            return STATUS_SUCCESS;
        }
        LogStr(dev, "  EDL skip evt:");
        for (ULONG i = 0; i < len && i < 12u; i++) { LogStr(dev, " "); LogHex64(dev, resp[i], 2); }
        LogStr(dev, "\r\n");
    }
    *respLen = 0;
    return STATUS_TIMEOUT;
}

/* EDL vendor command: opcode 0xFC00 with an EDL response header (rtype). */
static NTSTATUS TbEdlCommand(PTBDEVEXT dev, const UCHAR *cmd, ULONG cmdLen,
                             ULONG rtype, ULONG timeoutMs, UCHAR *resp, ULONG respCap,
                             ULONG *respLen, ULONG *hdrOff) {
    return TbEdlCommandEx(dev, EDL_PATCH_CMD_OPCODE, cmd, cmdLen, rtype,
                          timeoutMs, resp, respCap, respLen, hdrOff);
}

static BOOLEAN TbEdlProbe(PTBDEVEXT dev) {
    static const UCHAR cmd = EDL_PATCH_VER_REQ_CMD;
    UCHAR resp[64];
    ULONG len = 0;
    ULONG off = 0;
    NTSTATUS st = TbEdlCommand(dev, &cmd, 1, EDL_PATCH_VER_REQ_CMD,
                               INIT_WAIT_MS, resp, sizeof(resp), &len, &off);
    LogStr(dev, "  version req st=0x"); LogHex64(dev, (ULONG)st, 8);
    LogStr(dev, " len="); LogDec(dev, len);
    LogStr(dev, " bytes:");
    for (ULONG i = 0; i < len && i < 24; i++) { LogStr(dev, " "); LogHex64(dev, resp[i], 2); }
    LogStr(dev, "\r\n");
    LogFlushToFile(dev);
    if (!NT_SUCCESS(st)) return FALSE;

    /* Version struct (12 B): product_id(4) patch_ver(2) rom_ver(2) soc_id(4).
     * WCN3991+ (incl. WCN7850) answers with a command-complete whose payload has
     * one extra status byte between the EDL header and the struct
     * (btqca: memcpy(ver, edl->data + 1, sizeof(*ver))), so try off+3 first and
     * fall back to off+2 (older VSE layout). */
    if (len < off + 2u + 12u) {
        LogStr(dev, "  version payload too short\r\n");
        LogFlushToFile(dev);
        return FALSE;
    }
    ULONG voff = off + 3u;
    if (voff + 12u > len) voff = off + 2u;
    const UCHAR *v = resp + voff;
    ULONG prod = (ULONG)(v[0] | (v[1] << 8) | (v[2] << 16) | ((ULONG)v[3] << 24));
    ULONG patch = (ULONG)(v[4] | (v[5] << 8));
    ULONG rom = (ULONG)(v[6] | (v[7] << 8));
    ULONG soc = (ULONG)(v[8] | (v[9] << 8) | (v[10] << 16) | ((ULONG)v[11] << 24));
    if (rom == 0 || soc == 0) {
        voff = off + 2u;
        v = resp + voff;
        prod = (ULONG)(v[0] | (v[1] << 8) | (v[2] << 16) | ((ULONG)v[3] << 24));
        patch = (ULONG)(v[4] | (v[5] << 8));
        rom = (ULONG)(v[6] | (v[7] << 8));
        soc = (ULONG)(v[8] | (v[9] << 8) | (v[10] << 16) | ((ULONG)v[11] << 24));
    }
    dev->ProductId = prod;
    dev->PatchVer  = patch;
    dev->RomVer    = rom;
    dev->SocId     = soc;
    LogStr(dev, "  version@(off+"); LogDec(dev, voff - off);
    LogStr(dev, "): product=0x"); LogHex64(dev, dev->ProductId, 8);
    LogStr(dev, " soc=0x"); LogHex64(dev, dev->SocId, 8);
    LogStr(dev, " rom=0x"); LogHex64(dev, dev->RomVer, 4);
    LogStr(dev, " patch=0x"); LogHex64(dev, dev->PatchVer, 4);
    LogStr(dev, "\r\n");
    LogFlushToFile(dev);
    return dev->RomVer != 0 && dev->SocId != 0;
}

static BOOLEAN TbHexNibble(UCHAR c, UCHAR *out) {
    if (c >= '0' && c <= '9') { *out = (UCHAR)(c - '0'); return TRUE; }
    if (c >= 'a' && c <= 'f') { *out = (UCHAR)(c - 'a' + 10u); return TRUE; }
    if (c >= 'A' && c <= 'F') { *out = (UCHAR)(c - 'A' + 10u); return TRUE; }
    return FALSE;
}

static BOOLEAN TbParseBdAddrAscii(const UCHAR *buf, ULONG len, UCHAR outLsb[6]) {
    if (len < 17u) return FALSE;
    UCHAR msb[6];
    for (ULONG i = 0; i < 6u; i++) {
        UCHAR hi = 0, lo = 0;
        if (!TbHexNibble(buf[i * 3u], &hi) || !TbHexNibble(buf[i * 3u + 1u], &lo))
            return FALSE;
        if (i < 5u && buf[i * 3u + 2u] != ':' && buf[i * 3u + 2u] != '-')
            return FALSE;
        msb[i] = (UCHAR)((hi << 4) | lo);
    }
    BOOLEAN allZero = TRUE;
    for (ULONG i = 0; i < 6u; i++) {
        outLsb[5u - i] = msb[i];
        if (msb[i] != 0u) allZero = FALSE;
    }
    return !allZero;
}

static BOOLEAN TbDeriveBdAddrFromGuid(UCHAR outLsb[6]) {
    static const WCHAR kPath[] = L"\\Registry\\Machine\\SOFTWARE\\Microsoft\\Cryptography";
    static const WCHAR kVal[]  = L"MachineGuid";
    UNICODE_STRING keyName;
    MemZero(&keyName, sizeof(keyName));
    keyName.Length = (USHORT)(sizeof(kPath) - sizeof(WCHAR));
    keyName.MaximumLength = (USHORT)sizeof(kPath);
    keyName.Buffer = (PWSTR)kPath;
    UNICODE_STRING valName;
    MemZero(&valName, sizeof(valName));
    valName.Length = (USHORT)(sizeof(kVal) - sizeof(WCHAR));
    valName.MaximumLength = (USHORT)sizeof(kVal);
    valName.Buffer = (PWSTR)kVal;
    OBJECT_ATTRIBUTES oa;
    InitObjAttr(&oa, &keyName, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE);
    HANDLE hKey = NULL;
    if (!NT_SUCCESS(ZwOpenKey(&hKey, KEY_READ, &oa))) return FALSE;

    UCHAR buf[128];
    ULONG resLen = 0;
    NTSTATUS st = ZwQueryValueKey(hKey, &valName, KeyValuePartialInformation, buf, sizeof(buf), &resLen);
    ZwClose(hKey);
    if (!NT_SUCCESS(st)) return FALSE;
    KEY_VALUE_PARTIAL_INFORMATION *kv = (KEY_VALUE_PARTIAL_INFORMATION *)buf;
    if (kv->DataLength < 16u) return FALSE;

    ULONGLONG h = 14695981039346656037ULL;
    for (ULONG i = 0; i < kv->DataLength; i++) {
        h ^= (ULONGLONG)kv->Data[i];
        h *= 1099511628211ULL;
    }
    for (ULONG i = 0; i < 6u; i++) outLsb[i] = (UCHAR)((h >> (i * 8u)) & 0xFFu);
    outLsb[5] = (UCHAR)((outLsb[5] & 0xFEu) | 0x02u); /* unicast, locally administered */
    return TRUE;
}

/* Resolve device BD_ADDR (LSB-first for NVM Tag 2): factory persist bd_addr.bin
 * first, then per-machine MachineGuid hash, finally static fallback.
 * Returns TRUE when resolved from bd_addr.bin or MachineGuid; FALSE when only
 * the static fallback is available (e.g. early cold boot before HKLM\SOFTWARE
 * is mounted by smss.exe). */
static BOOLEAN TbResolveBdAddr(PTBDEVEXT dev, UCHAR outLsb[6], BOOLEAN logFallback) {
    PCSTR src = "fallback";
    BOOLEAN resolved = FALSE;
    static const UCHAR kFallback[6] = { 0x01u, 0x50u, 0x78u, 0x10u, 0x7Bu, 0x02u };
    MemCopy(outLsb, kFallback, 6u);

    PUCHAR raw = NULL; ULONG rawLen = 0;
    if (NT_SUCCESS(TbLoadFile("bd_addr.bin", &raw, &rawLen))) {
        if (TbParseBdAddrAscii(raw, rawLen, outLsb)) {
            src = "bd_addr.bin";
            resolved = TRUE;
        } else if (rawLen == 6u && !(raw[0] == 0xADu && raw[1] == 0x5Au && raw[2] == 0u && raw[3] == 0u)) {
            MemCopy(outLsb, raw, 6u);
            src = "bd_addr.bin(raw)";
            resolved = TRUE;
        }
        TbFree(raw);
    }
    if (!resolved && TbDeriveBdAddrFromGuid(outLsb)) {
        src = "MachineGuid";
        resolved = TRUE;
    }

    if (resolved || logFallback) {
        LogStr(dev, "  BD_ADDR ("); LogStr(dev, src); LogStr(dev, "): ");
        for (ULONG i = 6u; i > 0u; i--) {
            LogHex64(dev, outLsb[i - 1u], 2);
            if (i > 1u) LogChar(dev, ':');
        }
        LogStr(dev, "\r\n");
    }
    return resolved;
}

/* Patch NVM tags in memory: disable IBS + deep sleep, set target baudrate,
 * and populate BD_ADDR if zero/placeholder. */
static VOID TbPatchNvmTags(PTBDEVEXT dev, PUCHAR buf, ULONG fileLen, UCHAR targetQcaBaud, const UCHAR bdAddrLsb[6]) {
    if (fileLen < 4u) return;
    UCHAR tlvType = buf[0];
    ULONG tlvLen = (ULONG)buf[1] | ((ULONG)buf[2] << 8) | ((ULONG)buf[3] << 16);
    ULONG off = 4u;
    if (tlvType == 4u && fileLen >= 8u) {
        tlvType = buf[4];
        tlvLen = (ULONG)buf[5] | ((ULONG)buf[6] << 8) | ((ULONG)buf[7] << 16);
        off = 8u;
    }
    if (tlvType != TLV_TYPE_NVM || off + tlvLen > fileLen) return;
    ULONG end = off + tlvLen;
    while (off + 12u <= end) {
        USHORT tagId  = (USHORT)(buf[off] | ((USHORT)buf[off + 1u] << 8));
        USHORT tagLen = (USHORT)(buf[off + 2u] | ((USHORT)buf[off + 3u] << 8));
        if (off + 12u + (ULONG)tagLen > end) break;
        PUCHAR td = buf + off + 12u;
        if (tagId == 2u && tagLen == 6u) {
            BOOLEAN isPh = (td[0] == 0xADu && td[1] == 0x5Au && td[2] == 0u && td[3] == 0u && td[4] == 0u && td[5] == 0u);
            BOOLEAN isZr = (td[0] == 0u && td[1] == 0u && td[2] == 0u && td[3] == 0u && td[4] == 0u && td[5] == 0u);
            if (isPh || isZr)
                MemCopy(td, bdAddrLsb, 6u);
        } else if (tagId == 17u && tagLen >= 3u) {
            td[0] = (UCHAR)(td[0] & ~0x80u); /* IBS=0 */
            td[1] = targetQcaBaud;
        } else if (tagId == 27u && tagLen >= 1u) {
            td[0] = (UCHAR)(td[0] & ~0x01u); /* DEEP_SLEEP=0 */
        }
        off += 12u + (ULONG)tagLen;
    }
    LogStr(dev, "  NVM tags patched (IBS=0, SLEEP=0, baud=3.2M)\r\n");
}

/* EDL/TLV download: send the full TLV file from offset 0 (matching btqca.c).
 * For rampatch, byte 14 is download_mode (3 = QCA_SKIP_EVT_VSE_CC: only the
 * last segment is ACKed). */
static NTSTATUS TbDownloadTlv(PTBDEVEXT dev, PUCHAR tlv, ULONG tlvLen, ULONG tlvType, PCSTR tag) {
    if (tlvLen < 16u) return STATUS_INVALID_PARAMETER;
    ULONG remain = tlvLen;
    PUCHAR seg = tlv;
    UCHAR dnldMode = (tlvType == TLV_TYPE_PATCH) ? tlv[14] : 0u;
    UCHAR cmd[MAX_SIZE_PER_TLV_SEGMENT + 2];
    UCHAR resp[32];
    NTSTATUS last = STATUS_SUCCESS;

    LogStr(dev, "  downloading "); LogStr(dev, tag);
    LogStr(dev, " type="); LogDec(dev, tlvType);
    LogStr(dev, " mode="); LogDec(dev, dnldMode);
    LogStr(dev, " bytes="); LogDec(dev, remain);
    LogStr(dev, " tlvHdr=0x"); LogHex64(dev, TbReadBe32(tlv), 8);
    LogStr(dev, "\r\n");
    LogFlushToFile(dev);

    while (remain > 0 && __atomic_load_n(&dev->StopThread, __ATOMIC_ACQUIRE) == 0) {
        ULONG segSize = (remain > MAX_SIZE_PER_TLV_SEGMENT) ? MAX_SIZE_PER_TLV_SEGMENT : remain;
        BOOLEAN isLast = (remain <= segSize);
        cmd[0] = EDL_PATCH_TLV_REQ_CMD;
        cmd[1] = (UCHAR)segSize;
        for (ULONG i = 0; i < segSize; i++) cmd[2 + i] = seg[i];

        BOOLEAN waitAck = isLast || (dnldMode != 1u && dnldMode != 3u);
        NTSTATUS st;
        if (waitAck) {
            ULONG len = 0, off = 0;
            st = TbEdlCommand(dev, cmd, segSize + 2u, EDL_PATCH_TLV_REQ_CMD,
                              3000u, resp, sizeof(resp), &len, &off);
            if (NT_SUCCESS(st) && len > off + 2u && resp[off + 2u] != 0) {
                __atomic_add_fetch(&dev->EdlNakCount, 1, __ATOMIC_RELAXED);
                LogStr(dev, "    segment NAK result="); LogDec(dev, resp[off + 2u]);
                LogStr(dev, "\r\n");
                last = STATUS_UNSUCCESSFUL;
            }
        } else {
            UCHAR frame[MAX_SIZE_PER_TLV_SEGMENT + 8];
            frame[0] = (UCHAR)(EDL_PATCH_CMD_OPCODE & 0xFFu);
            frame[1] = (UCHAR)(EDL_PATCH_CMD_OPCODE >> 8);
            frame[2] = (UCHAR)(segSize + 2u);
            for (ULONG i = 0; i < segSize + 2u; i++) frame[3u + i] = cmd[i];
            st = TbSeSend(dev, HCI_PKT_COMMAND, frame, 3u + segSize + 2u, 3000u);
        }
        __atomic_add_fetch(&dev->EdlSegments, 1, __ATOMIC_RELAXED);
        if (!NT_SUCCESS(st)) {
            LogStr(dev, "    segment failed st=0x"); LogHex64(dev, (ULONG)st, 8);
            LogStr(dev, " seg="); LogDec(dev, segSize);
            LogStr(dev, " left="); LogDec(dev, remain);
            LogStr(dev, "\r\n");
            LogFlushToFile(dev);
            return NT_SUCCESS(last) ? st : last;
        }
        seg += segSize;
        remain -= segSize;
    }
    LogStr(dev, "  "); LogStr(dev, tag);
    LogStr(dev, " done: segments="); LogDec(dev, dev->EdlSegments);
    LogStr(dev, " naks="); LogDec(dev, dev->EdlNakCount);
    LogStr(dev, "\r\n");
    LogFlushToFile(dev);
    return last;
}

static VOID TbReadBuildInfo(PTBDEVEXT dev) {
    static const UCHAR cmd = EDL_GET_BUILD_INFO_CMD;
    UCHAR resp[128];
    ULONG len = 0;
    ULONG off = 0;
    NTSTATUS st = TbEdlCommand(dev, &cmd, 1, EDL_GET_BUILD_INFO_CMD,
                               3000u, resp, sizeof(resp), &len, &off);
    LogStr(dev, "  build_info st=0x"); LogHex64(dev, (ULONG)st, 8);
    LogStr(dev, " len="); LogDec(dev, len);
    LogStr(dev, "\r\n");
    if (NT_SUCCESS(st) && len > off + 2u)
        LogBuildInfo(dev, resp + off + 2u, len - off - 2u);
    LogFlushToFile(dev);
}

static VOID TbReadBoardId(PTBDEVEXT dev) {
    static const UCHAR cmd = EDL_GET_BID_REQ_CMD;
    UCHAR resp[16];
    ULONG len = 0;
    ULONG off = 0;
    NTSTATUS st = TbEdlCommand(dev, &cmd, 1, EDL_GET_BID_REQ_CMD,
                               3000u, resp, sizeof(resp), &len, &off);
    if (NT_SUCCESS(st) && len >= off + 5u) {
        /* btqca: bid = (data[1] << 8) + data[2] */
        dev->BoardId = (ULONG)(((ULONG)resp[off + 3u] << 8) + resp[off + 4u]);
        LogStr(dev, "  board_id=0x"); LogHex64(dev, dev->BoardId, 4); LogStr(dev, "\r\n");
    } else {
        LogStr(dev, "  board_id st=0x"); LogHex64(dev, (ULONG)st, 8); LogStr(dev, "\r\n");
    }
}

static VOID TbDisableLogging(PTBDEVEXT dev) {
    /* qca_disable_soc_logging(): HCI command 0xFC17, params {0x14, 0x00},
     * response is a plain command-complete (no EDL header). */
    static const UCHAR cmd[2] = { QCA_DISABLE_LOGGING_SUB_OP, 0x00 };
    UCHAR resp[16];
    ULONG len = 0;
    NTSTATUS st = TbEdlCommandEx(dev, QCA_DISABLE_LOGGING, cmd, 2, 0xFFFFFFFFu,
                                 3000u, resp, sizeof(resp), &len, NULL);
    LogStr(dev, "  disable_logging st=0x"); LogHex64(dev, (ULONG)st, 8); LogStr(dev, "\r\n");
}

static VOID TbHciReset(PTBDEVEXT dev) {
    UCHAR frame[3];
    frame[0] = (UCHAR)(HCI_OP_RESET & 0xFFu);
    frame[1] = (UCHAR)(HCI_OP_RESET >> 8);
    frame[2] = 0;
    NTSTATUS st = TbSeSend(dev, HCI_PKT_COMMAND, frame, 3u, 3000u);
    LogStr(dev, "  HCI_Reset sent st=0x"); LogHex64(dev, (ULONG)st, 8); LogStr(dev, "\r\n");
    LogFlushToFile(dev);
}

/* Fast-path probe: if the controller is already running patched firmware at
 * 3.2 Mbaud with the expected BD_ADDR (e.g. D3->D0 resume or driver restart),
 * skip the ~2 s BT_EN reset + 270 KB rampatch/NVM download. */
static BOOLEAN TbTryFastBringup(PTBDEVEXT dev, const UCHAR wantBd[6]) {
    __atomic_store_n(&dev->SeReconfig, 1, __ATOMIC_RELEASE);
    SleepMs(5);
    BOOLEAN clkOk = TbGccSetFreq(dev, S6_CFG_VAL, S6_M_51P2M, S6_N_51P2M, S6_D_51P2M);
    if (clkOk) TbSeInit(dev, 51200000u, BT_MAX_BAUD, BT_INIT_OVERSAMPLING, FALSE);
    TbRingReset(&dev->EventRing);
    __atomic_store_n(&dev->SeReconfig, 0, __ATOMIC_RELEASE);
    if (!clkOk) return FALSE;
    SleepMs(10);

    TbHciReset(dev);
    UCHAR ccStatus = 0xFFu;
    if (!TbWaitCmdComplete(dev, HCI_OP_RESET, 250u, &ccStatus) || ccStatus != 0u)
        return FALSE;

    /* Confirm BD_ADDR matches (ensures NVM/factory MAC updates still trigger
     * a full reload when transitioning from an older driver). */
    static const UCHAR kReadBd[3] = { 0x09u, 0x10u, 0x00u }; /* HCI_Read_BD_ADDR */
    if (!NT_SUCCESS(TbSeSend(dev, HCI_PKT_COMMAND, kReadBd, 3u, 500u)))
        return FALSE;
    UCHAR payload[32];
    ULONG waited = 0;
    BOOLEAN bdMatch = FALSE;
    while (waited < 250u && __atomic_load_n(&dev->StopThread, __ATOMIC_ACQUIRE) == 0) {
        ULONG len = 0;
        if (TbWaitAnyEvent(dev, payload, sizeof(payload), &len, 10u)) {
            if (len >= 12u && payload[0] == HCI_EV_COMMAND_COMPLETE &&
                payload[3] == 0x09u && payload[4] == 0x10u && payload[5] == 0u) {
                bdMatch = TRUE;
                for (ULONG i = 0; i < 6u; i++) {
                    if (payload[6u + i] != wantBd[i]) { bdMatch = FALSE; break; }
                }
                break;
            }
            continue;
        }
        waited += 10u;
    }
    if (!bdMatch) {
        LogStr(dev, "  fast-path BD_ADDR mismatch -> full reload\r\n");
        return FALSE;
    }

    TbReadBuildInfo(dev);
    TbRingReset(&dev->EventRing);
    TbRingReset(&dev->AclRing);
    __atomic_store_n(&dev->ControllerReady, 1, __ATOMIC_RELEASE);
    LogStr(dev, "[TBBT] controller READY (fast-path, FW cached) baud=3200000\r\n");
    LogFlushToFile(dev);
    return TRUE;
}

/* Full controller bring-up body. Runs at PASSIVE_LEVEL inside async start / D0 resume. */
static BOOLEAN TbBringupControllerInner(PTBDEVEXT dev) {
    LogStr(dev, "[TBBT] --- controller bring-up ---\r\n");
    LogFlushToFile(dev);

    UCHAR bdAddr[6];
    /* During early cold boot, HKLM\SOFTWARE may not be mounted yet by smss.exe.
     * Skip the fast-path probe in that case (cold boot needs full download anyway)
     * and re-resolve BD_ADDR right before NVM patching once SOFTWARE is mounted. */
    BOOLEAN bdResolved = TbResolveBdAddr(dev, bdAddr, FALSE);

    if (bdResolved && TbTryFastBringup(dev, bdAddr))
        return TRUE;

    /* Restore 7.3728 MHz / 115200 for cold EDL bring-up */
    __atomic_store_n(&dev->SeReconfig, 1, __ATOMIC_RELEASE);
    SleepMs(5);
    (VOID)TbGccSetFreq(dev, S6_CFG_VAL, S6_M_7P3728M, S6_N_7P3728M, S6_D_7P3728M);
    TbSeInit(dev, 7372800u, BT_DEFAULT_BAUD, BT_INIT_OVERSAMPLING, TRUE);
    TbRingReset(&dev->EventRing);
    __atomic_store_n(&dev->SeReconfig, 0, __ATOMIC_RELEASE);
    SleepMs(5);

    /* 1. BT_EN pulse. shortcut: assumes WCN7850 main rails are already up
     *    (the Wi-Fi/PCIe side of the same module works under Windows), so no
     *    RPMh/SPMI power voting is performed here. */
    LogStr(dev, "  pre-en: g16_io=0x"); LogHex64(dev, TbTlmmRead(dev, 16u, TLMM_GPIO_OUT), 8);
    LogStr(dev, " g18_io=0x"); LogHex64(dev, TbTlmmRead(dev, GPIO_SW_CTRL, TLMM_GPIO_OUT), 8);
    LogStr(dev, " ios=0x"); LogHex64(dev, SeW(dev, SE_GENI_IOS), 8);
    LogStr(dev, "\r\n");
    TbTlmmPulseBtEn(dev);
    SleepMs(150);
    LogStr(dev, "  post-en: ios=0x"); LogHex64(dev, SeW(dev, SE_GENI_IOS), 8);
    LogStr(dev, " s_stat=0x"); LogHex64(dev, SeW(dev, SE_GENI_STATUS), 8);
    LogStr(dev, " rx_fifo=0x"); LogHex64(dev, SeW(dev, SE_GENI_RX_FIFO_STATUS), 8);
    LogStr(dev, "\r\n");
    LogFlushToFile(dev);

    /* 2. EDL at 115200 */
    if (!TbEdlProbe(dev)) {
        LogStr(dev, "[TBBT] EDL probe FAILED (no 0xFC00/0x19 response)\r\n");
        LogFlushToFile(dev);
        return FALSE;
    }

    /* 2b. switch to 3.2 Mbaud before downloading 270 KB rampatch */
    __atomic_store_n(&dev->SeReconfig, 1, __ATOMIC_RELEASE);
    SleepMs(5);
    SeR(dev, SE_UART_MANUAL_RFR, 0x80000002u);
    SeR(dev, SE_UART_TX_TRANS_CFG, 0x00000002u);
    { /* send 0xFC48/3.2M without waiting for CC at old baud */
        UCHAR frame[4] = { (UCHAR)(HCI_SET_BAUDRATE_OPCODE & 0xFFu),
                           (UCHAR)(HCI_SET_BAUDRATE_OPCODE >> 8),
                           1u, (UCHAR)HCI_BAUDRATE_3200000 };
        NTSTATUS bst = TbSeSend(dev, HCI_PKT_COMMAND, frame, 4u, 1000u);
        LogStr(dev, "  baudrate 3.2M cmd st=0x"); LogHex64(dev, (ULONG)bst, 8); LogStr(dev, "\r\n");
    }
    SleepMs(15);
    (VOID)TbGccSetFreq(dev, S6_CFG_VAL, S6_M_51P2M, S6_N_51P2M, S6_D_51P2M);
    TbSeInit(dev, 51200000u, BT_MAX_BAUD, BT_INIT_OVERSAMPLING, FALSE);
    TbRingReset(&dev->EventRing);
    __atomic_store_n(&dev->SeReconfig, 0, __ATOMIC_RELEASE);
    SleepMs(20);
    LogFlushToFile(dev);

    /* 3. rampatch */
    PUCHAR fw = NULL; ULONG fwLen = 0;
    NTSTATUS st = TbLoadFile(FW_PATCH_NAME, &fw, &fwLen);
    if (!NT_SUCCESS(st)) {
        LogStr(dev, "[TBBT] open " FW_PATCH_NAME " failed st=0x");
        LogHex64(dev, (ULONG)st, 8); LogStr(dev, "\r\n");
        LogFlushToFile(dev);
        return FALSE;
    }
    LogStr(dev, "  " FW_PATCH_NAME " size="); LogDec(dev, fwLen);
    LogStr(dev, " type0="); LogHex64(dev, TbReadBe32(fw), 8); LogStr(dev, "\r\n");
    st = TbDownloadTlv(dev, fw, fwLen, TLV_TYPE_PATCH, FW_PATCH_NAME);
    TbFree(fw);
    if (!NT_SUCCESS(st)) { LogFlushToFile(dev); return FALSE; }
    SleepMs(10);

    /* 4. board id + NVM. btqca's qca_get_nvm_name_by_board() yields
     * "hmtnv<rom>.b<bid>" when the board id is neither 0x0 nor 0xffff, and
     * "hmtnv<rom>.bin" otherwise. */
    TbReadBoardId(dev);
    char nvmName[48];
    ULONG np = 0;
    static const char stem[] = "hmtnv20.";
    for (ULONG i = 0; stem[i]; i++) nvmName[np++] = stem[i];
    if (dev->BoardId != 0u && dev->BoardId != 0xffffu) {
        static const char hex[] = "0123456789abcdef";
        char digs[8];
        ULONG d = 0;
        ULONG v = dev->BoardId;
        do { digs[d++] = hex[v & 0xF]; v >>= 4; } while (v && d < 8);
        if (d < 2) d = 2;
        for (ULONG i = d; i > 0; i--) nvmName[np++] = digs[i - 1];
        nvmName[np] = 0;
    } else {
        nvmName[np++] = 'b'; nvmName[np++] = 'i'; nvmName[np++] = 'n';
        nvmName[np] = 0;
    }
    LogStr(dev, "  nvm name: ");
    for (ULONG i = 0; i < np; i++) LogChar(dev, nvmName[i]);
    LogStr(dev, "\r\n");

    /* Candidates: the Linux name (no extension), that name + ".bin" (how the
     * blobs are staged on Windows), then the board-independent hmtnv20.bin. */
    PUCHAR nvm = NULL; ULONG nvmLen = 0;
    char alt[52];
    ULONG ap = 0;
    for (ULONG i = 0; nvmName[i] && ap < 48; i++) alt[ap++] = nvmName[i];
    alt[ap++] = '.'; alt[ap++] = 'b'; alt[ap++] = 'i'; alt[ap++] = 'n'; alt[ap] = 0;
    st = TbLoadFile(nvmName, &nvm, &nvmLen);
    if (!NT_SUCCESS(st)) st = TbLoadFile(alt, &nvm, &nvmLen);
    if (!NT_SUCCESS(st)) {
        LogStr(dev, "  nvm candidate not found, trying hmtnv20.bin\r\n");
        st = TbLoadFile("hmtnv20.bin", &nvm, &nvmLen);
        if (NT_SUCCESS(st)) LogStr(dev, "  using fallback hmtnv20.bin\r\n");
    }
    if (NT_SUCCESS(st)) {
        LogStr(dev, "  nvm size="); LogDec(dev, nvmLen); LogStr(dev, "\r\n");
        if (!bdResolved) {
            for (ULONG tries = 0; tries < 30u && !bdResolved &&
                 __atomic_load_n(&dev->StopThread, __ATOMIC_ACQUIRE) == 0; tries++) {
                bdResolved = TbResolveBdAddr(dev, bdAddr, FALSE);
                if (!bdResolved) SleepMs(50);
            }
            if (!bdResolved)
                (VOID)TbResolveBdAddr(dev, bdAddr, TRUE);
        }
        TbPatchNvmTags(dev, nvm, nvmLen, (UCHAR)HCI_BAUDRATE_3200000, bdAddr);
        st = TbDownloadTlv(dev, nvm, nvmLen, TLV_TYPE_NVM, nvmName);
        TbFree(nvm);
    }
    if (!nvm || !NT_SUCCESS(st)) {
        LogStr(dev, "[TBBT] NVM download failed st=0x"); LogHex64(dev, (ULONG)st, 8);
        LogStr(dev, "\r\n");
        LogFlushToFile(dev);
        return FALSE;
    }
    LogFlushToFile(dev);

    /* 5. activate patch + disable logging */
    TbDisableLogging(dev);

    /* 6. HCI_Reset and wait for Command Complete */
    TbHciReset(dev);
    {
        UCHAR ccStatus = 0xFFu;
        BOOLEAN cc = TbWaitCmdComplete(dev, HCI_OP_RESET, 2000u, &ccStatus);
        LogStr(dev, "  post-DL HCI_Reset cc="); LogDec(dev, cc ? 1u : 0u);
        LogStr(dev, " status="); LogDec(dev, ccStatus); LogStr(dev, "\r\n");
        LogFlushToFile(dev);
        if (!cc || ccStatus != 0) return FALSE;
    }

    /* 7. FW build info (0x20) */
    TbReadBuildInfo(dev);

    /* Bring-up events were consumed by our internal waiters; handing stale EDL
     * command-completes to bthport would confuse its HCI state machine. */
    TbRingReset(&dev->EventRing);
    TbRingReset(&dev->AclRing);
    __atomic_store_n(&dev->ControllerReady, 1, __ATOMIC_RELEASE);
    LogStr(dev, "[TBBT] controller READY: soc=0x"); LogHex64(dev, dev->SocId, 8);
    LogStr(dev, " rom=0x"); LogHex64(dev, dev->RomVer, 4);
    LogStr(dev, " patch=0x"); LogHex64(dev, dev->PatchVer, 4);
    LogStr(dev, " LMP=0x"); LogHex64(dev, dev->LmpVersion, 4);
    LogStr(dev, " HCI_rev=0x"); LogHex64(dev, dev->HciRevision, 4);
    LogStr(dev, " baud="); LogDec(dev, dev->Baud);
    LogStr(dev, "\r\n");
    LogFlushToFile(dev);
    return TRUE;
}

/* Temporarily raise OS timer resolution ONLY during bring-up so SleepMs(1) and
 * RX_REPOLL_MS don't stall 15.625 ms per tick when booting before display init. */
static BOOLEAN TbBringupController(PTBDEVEXT dev) {
    LARGE_INTEGER freq, t0, t1;
    t0 = KeQueryPerformanceCounter(&freq);
    (VOID)ExSetTimerResolution(5000u, TRUE);
    BOOLEAN ok = TbBringupControllerInner(dev);
    (VOID)ExSetTimerResolution(5000u, FALSE);
    t1 = KeQueryPerformanceCounter(NULL);
    ULONG ms = (freq.QuadPart > 0)
        ? (ULONG)(((t1.QuadPart - t0.QuadPart) * 1000LL) / freq.QuadPart)
        : 0u;
    LogStr(dev, "[TBBT] bringup ok="); LogDec(dev, ok ? 1u : 0u);
    LogStr(dev, " elapsed="); LogDec(dev, ms); LogStr(dev, "ms\r\n");
    LogFlushToFile(dev);
    return ok;
}

static VOID TbBringupThreadProc(PVOID Context) {
    PTBDEVEXT dev = (PTBDEVEXT)Context;
    BOOLEAN ok = TbBringupController(dev);
    if (!ok) {
        LogStr(dev, "[TBBT] async bring-up INCOMPLETE - device will still answer version/caps\r\n");
        LogFlushToFile(dev);
    }
    KeSetEvent(&dev->BringupDoneEvent, IO_NO_INCREMENT, FALSE);
    PsTerminateSystemThread(STATUS_SUCCESS);
}

/* ============================ IBS ========================================== */
/* shortcut: IBS is implemented only as pass-through of the 1-byte indications;
 * we never sleep the UART (32 kHz sleep clock is not owned by this driver). */
static VOID TbIbsSend(PTBDEVEXT dev, UCHAR ibsType) {
    KIRQL irql = KeAcquireSpinLockRaiseToDpc(&dev->TxRing.Lock);
    if (dev->TxRing.Count < RING_SLOTS) {
        TB_SLOT *s = &dev->TxRing.Slots[dev->TxRing.Tail];
        s->Len = 0;
        s->Type = ibsType;
        s->Ibs = TRUE;
        s->Valid = TRUE;
        dev->TxRing.Tail = (dev->TxRing.Tail + 1u) % RING_SLOTS;
        dev->TxRing.Count++;
        __atomic_add_fetch(&dev->IbsTxCount, 1, __ATOMIC_RELAXED);
    }
    KeMemoryBarrier();
    KeReleaseSpinLock(&dev->TxRing.Lock, irql);
    KeSetEvent(&dev->RxEvent, IO_NO_INCREMENT, FALSE);
}

/* ============================ dispatch ===================================== */
static NTSTATUS TbbtDispatchDeviceControl(PDEVICE_OBJECT DevObj, PIRP Irp) {
    PTBDEVEXT dev = (PTBDEVEXT)DevObj->DeviceExtension;
    PIO_STACK_LOCATION sp = IoGetCurrentIrpStackLocation(Irp);
    ULONG ioctl = sp->Parameters.DeviceIoControl.IoControlCode;
    NTSTATUS st = STATUS_SUCCESS;
    ULONG info = 0;

    /* All BTHX IOCTLs are METHOD_NEITHER: in = Type3InputBuffer, out = UserBuffer */
    ULONG traceId = dev->IoLogLeft;
    if (traceId != 0u) {
        dev->IoLogLeft--;
        LogStr(dev, "[IOCTL] "); LogHex64(dev, ioctl, 8);
        LogStr(dev, " in="); LogDec(dev, sp->Parameters.DeviceIoControl.InputBufferLength);
        LogStr(dev, " out="); LogDec(dev, sp->Parameters.DeviceIoControl.OutputBufferLength);
        LogStr(dev, "\r\n");
    }

    PVOID inBuf = sp->Parameters.DeviceIoControl.Type3InputBuffer;
    PVOID outBuf = Irp->UserBuffer;
    ULONG inLen = sp->Parameters.DeviceIoControl.InputBufferLength;
    ULONG outLen = sp->Parameters.DeviceIoControl.OutputBufferLength;

    switch (ioctl) {
    case IOCTL_BTHX_GET_VERSION:
        if (outLen < sizeof(ULONG) || outBuf == NULL) {
            st = STATUS_INVALID_BUFFER_SIZE;
        } else {
            *(PULONG)outBuf = 1;
            info = sizeof(ULONG);
            st = STATUS_SUCCESS;
        }
        break;

    case IOCTL_BTHX_SET_VERSION:
        if (inLen < sizeof(ULONG) || inBuf == NULL) {
            st = STATUS_INVALID_BUFFER_SIZE;
        } else if (*(PULONG)inBuf != 1) {
            st = STATUS_INVALID_PARAMETER;
        } else {
            st = STATUS_SUCCESS;
        }
        break;

    case IOCTL_BTHX_QUERY_CAPABILITIES:
        if (outLen < sizeof(BTHX_CAPABILITIES) || outBuf == NULL) {
            st = STATUS_INVALID_BUFFER_SIZE;
        } else {
            BTHX_CAPABILITIES *caps = (BTHX_CAPABILITIES *)outBuf;
            caps->MaxAclTransferInSize = 1025u;  /* what BthMini expects (payload + 1) */
            caps->ScoSupport = 0u;               /* ScoSupportNone: skip HFP eSCO setup to avoid 20s A2DP switch stall */
            caps->MaxScoChannels = 0u;
            caps->IsDeviceIdleCapable = TRUE;    /* allow Modern Standby D2/D3 suspend */
            caps->IsDeviceWakeCapable = FALSE;   /* no GPIO/GIC wake source */
            info = sizeof(BTHX_CAPABILITIES);
            st = STATUS_SUCCESS;
        }
        break;

    case IOCTL_BTHX_WRITE_HCI: {
        if (inLen < FIELD_OFFSET(BTHX_HCI_READ_WRITE_CONTEXT, Data) || inBuf == NULL) {
            st = STATUS_INVALID_BUFFER_SIZE;
            break;
        }
        BTHX_HCI_READ_WRITE_CONTEXT *ctx = (BTHX_HCI_READ_WRITE_CONTEXT *)inBuf;
        ULONG dataLen = ctx->DataLen;
        if (dataLen > inLen - FIELD_OFFSET(BTHX_HCI_READ_WRITE_CONTEXT, Data)) {
            st = STATUS_INVALID_BUFFER_SIZE;
            break;
        }

        BOOLEAN ibsFlag = (ctx->Type & IBS_FLAG_TX) != 0;
        UCHAR type = (UCHAR)(ctx->Type & ~IBS_FLAG_TX);

        if (ibsFlag) {
            /* 0x81/0x82/0x83 -> IBS indication; data is empty */
            if (type == HCI_IBS_WAKE_IND || type == HCI_IBS_WAKE_ACK || type == HCI_IBS_SLEEP_IND)
                TbIbsSend(dev, type);
            else if (type == HCI_PKT_COMMAND || type == HCI_PKT_ACL)
                TbIbsSend(dev, HCI_IBS_WAKE_IND);  /* wake before real traffic */
            if (outBuf != NULL && outLen >= sizeof(ULONG)) {
                *(PULONG)outBuf = 0;
                info = sizeof(ULONG);
            }
            st = STATUS_SUCCESS;
            break;
        }

        if (dataLen > SLOT_MAX) {
            st = STATUS_INVALID_BUFFER_SIZE;
            break;
        }

        KIRQL irql = KeAcquireSpinLockRaiseToDpc(&dev->TxRing.Lock);
        if (dev->TxRing.Count >= RING_SLOTS) {
            KeReleaseSpinLock(&dev->TxRing.Lock, irql);
            st = STATUS_UNSUCCESSFUL;
            break;
        }
        TB_SLOT *s = &dev->TxRing.Slots[dev->TxRing.Tail];
        s->Len = dataLen;
        s->Type = type;
        s->Ibs = FALSE;
        for (ULONG i = 0; i < dataLen; i++) s->Data[i] = ctx->Data[i];
        s->Valid = TRUE;
        dev->TxRing.Tail = (dev->TxRing.Tail + 1u) % RING_SLOTS;
        dev->TxRing.Count++;
        KeMemoryBarrier();
        KeReleaseSpinLock(&dev->TxRing.Lock, irql);
        /* The RX thread drains TxRing; nudge it. */
        KeSetEvent(&dev->RxEvent, IO_NO_INCREMENT, FALSE);
        if (outBuf != NULL && outLen >= sizeof(ULONG)) {
            *(PULONG)outBuf = dataLen;
            info = sizeof(ULONG);
        }
        st = STATUS_SUCCESS;
        break;
    }

    case IOCTL_BTHX_READ_HCI: {
        if (inLen < sizeof(ULONG) || inBuf == NULL || outBuf == NULL) {
            st = STATUS_INVALID_BUFFER_SIZE;
            break;
        }
        ULONG wantType = *(PULONG)inBuf;
        TB_RING *ring = NULL;
        if (wantType == HCI_PKT_EVENT || wantType == HCI_PKT_VENDOR)
            ring = &dev->EventRing;
        else if (wantType == HCI_PKT_ACL)
            ring = &dev->AclRing;
        else {
            /* SCO / ISO / unknown: not supported */
            st = STATUS_NOT_SUPPORTED;
            break;
        }

        if (outLen < FIELD_OFFSET(BTHX_HCI_READ_WRITE_CONTEXT, Data)) {
            st = STATUS_INVALID_BUFFER_SIZE;
            break;
        }
        ULONG cap = outLen - FIELD_OFFSET(BTHX_HCI_READ_WRITE_CONTEXT, Data);
        TB_IRPQ *q = (wantType == HCI_PKT_ACL) ? &dev->AclIrpQ : &dev->EventIrpQ;

        KIRQL irql = KeAcquireSpinLockRaiseToDpc(&ring->Lock);
        ULONG gotLen = 0;
        BOOLEAN got = FALSE;
        /* Never hand internal bring-up/EDL events to bthport; park until READY. */
        if (__atomic_load_n(&dev->ControllerReady, __ATOMIC_ACQUIRE) != 0u) {
            got = TbRingPopLocked(ring, &((BTHX_HCI_READ_WRITE_CONTEXT *)outBuf)->Type,
                                  ((BTHX_HCI_READ_WRITE_CONTEXT *)outBuf)->Data, cap, &gotLen);
        }
        if (!got) {
            /* Nothing buffered: park the IRP so bthport waits for the packet
             * instead of spinning on an empty completion. */
            if (q->Count >= IRPQ_SLOTS || __atomic_load_n(&dev->StopThread, __ATOMIC_ACQUIRE) != 0) {
                KeReleaseSpinLock(&ring->Lock, irql);
                st = STATUS_INSUFFICIENT_RESOURCES;
                break;
            }
            IoMarkIrpPending(Irp);
            IoSetCancelRoutine(Irp, TbbtCancelIrp);
            if (Irp->Cancel && IoSetCancelRoutine(Irp, NULL) != NULL) {
                KeReleaseSpinLock(&ring->Lock, irql);
                Irp->IoStatus.Status = STATUS_CANCELLED;
                Irp->IoStatus.Information = 0;
                IofCompleteRequest(Irp, IO_NO_INCREMENT);
                return STATUS_PENDING;   /* marked pending: must return pending */
            }
            (void)TbIrpQueuePush(q, Irp);
            KeReleaseSpinLock(&ring->Lock, irql);
            if (traceId != 0u) LogStr(dev, "  -> PENDING\r\n");
            return STATUS_PENDING;
        }
        KeReleaseSpinLock(&ring->Lock, irql);
        BTHX_HCI_READ_WRITE_CONTEXT *out = (BTHX_HCI_READ_WRITE_CONTEXT *)outBuf;
        out->DataLen = gotLen;
        info = FIELD_OFFSET(BTHX_HCI_READ_WRITE_CONTEXT, Data) + gotLen;
        st = STATUS_SUCCESS;
        break;
    }

    default:
        /* Unknown IRP_MJ_DEVICE_CONTROL -> forward to BthMini (lower driver) */
        IoCopyCurrentIrpStackLocationToNext(Irp);
        return IofCallDriver(dev->LowerDevice, Irp);
    }

    if (traceId != 0u) {
        LogStr(dev, "  -> st=0x"); LogHex64(dev, (ULONG)st, 8);
        LogStr(dev, " info="); LogDec(dev, info); LogStr(dev, "\r\n");
    }
    Irp->IoStatus.Status = st;
    Irp->IoStatus.Information = info;
    IofCompleteRequest(Irp, IO_NO_INCREMENT);
    return st;
}

static NTSTATUS TbbtDispatchCreate(PDEVICE_OBJECT DevObj, PIRP Irp) {
    PTBDEVEXT dev = (PTBDEVEXT)DevObj->DeviceExtension;
    IoCopyCurrentIrpStackLocationToNext(Irp);
    return IofCallDriver(dev->LowerDevice, Irp);
}

static NTSTATUS TbbtDispatchClose(PDEVICE_OBJECT DevObj, PIRP Irp) {
    PTBDEVEXT dev = (PTBDEVEXT)DevObj->DeviceExtension;
    IoCopyCurrentIrpStackLocationToNext(Irp);
    return IofCallDriver(dev->LowerDevice, Irp);
}

/* ============================ PnP ========================================== */
static NTSTATUS TbbtSyncCompletion(PDEVICE_OBJECT DevObj, PIRP Irp, PVOID Context) {
    (void)DevObj; (void)Irp;
    KeSetEvent((PKEVENT)Context, IO_NO_INCREMENT, FALSE);
    return STATUS_MORE_PROCESSING_REQUIRED;
}

static NTSTATUS TbbtForwardSync(PTBDEVEXT dev, PIRP Irp) {
    KEVENT ev;
    KeInitializeEvent(&ev, NotificationEvent, FALSE);
    IoCopyCurrentIrpStackLocationToNext(Irp);
    IoSetCompletionRoutine(Irp, TbbtSyncCompletion, &ev);
    NTSTATUS st = IofCallDriver(dev->LowerDevice, Irp);
    if (st == STATUS_PENDING) {
        KeWaitForSingleObject(&ev, Executive, KernelMode, FALSE, NULL);
        st = Irp->IoStatus.Status;
    }
    return st;
}

static VOID TbbtStopHardware(PTBDEVEXT dev) {
    if (dev->PowerCbReg) {
        (VOID)PoUnregisterPowerSettingCallback(dev->PowerCbReg);
        dev->PowerCbReg = NULL;
    }
    __atomic_store_n(&dev->Started, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&dev->ControllerReady, 0, __ATOMIC_RELEASE);
    __atomic_store_n(&dev->StopThread, 1, __ATOMIC_RELEASE);
    KeSetEvent(&dev->StopEvent, IO_NO_INCREMENT, FALSE);
    KeSetEvent(&dev->RxEvent, IO_NO_INCREMENT, FALSE);

    if (dev->BringupThread) {
        KeWaitForSingleObject(dev->BringupThread, Executive, KernelMode, FALSE, NULL);
        ObfDereferenceObject(dev->BringupThread);
        dev->BringupThread = NULL;
    }

    if (dev->ThreadObject) {
        KeWaitForSingleObject(dev->ThreadObject, Executive, KernelMode, FALSE, NULL);
        ObfDereferenceObject(dev->ThreadObject);
        dev->ThreadObject = NULL;
    }

    if (dev->Se) {
        SeR(dev, SE_GENI_M_CMD_CTRL_REG, M_GENI_CMD_ABORT);
        SeR(dev, SE_GENI_S_CMD_CTRL_REG, S_GENI_CMD_ABORT);
        SeR(dev, SE_GENI_M_IRQ_CLEAR, M_GENI_M_IRQ_ALL);
        SeR(dev, SE_GENI_S_IRQ_CLEAR, M_GENI_S_IRQ_ALL);
        SeR(dev, SE_GENI_DMA_MODE_EN, 0);
        SeR(dev, SE_GENI_CGC_CTRL, 0);
        KeMemoryBarrier();
        MmUnmapIoSpace((PVOID)dev->Se, SE_SIZE);
        dev->Se = NULL;
    }
    if (dev->Wrap) { MmUnmapIoSpace((PVOID)dev->Wrap, WRAP_SIZE); dev->Wrap = NULL; }
    if (dev->Tlmm) { MmUnmapIoSpace((PVOID)dev->Tlmm, TLMM_SIZE); dev->Tlmm = NULL; }
    if (dev->Gcc)  { MmUnmapIoSpace((PVOID)dev->Gcc, GCC_SIZE);  dev->Gcc = NULL; }

    /* Parked reads must be completed before the rings they wait on are reset. */
    TbbtDrainIrpQueue(&dev->EventRing, &dev->EventIrpQ);
    TbbtDrainIrpQueue(&dev->AclRing, &dev->AclIrpQ);

    TbRingReset(&dev->TxRing);
    TbRingReset(&dev->EventRing);
    TbRingReset(&dev->AclRing);
    KeFlushQueuedDpcs();
    LogFlushToFile(dev);
}

static BOOLEAN TbbtMapAll(PTBDEVEXT dev) {
    PHYSICAL_ADDRESS pa;
    pa.QuadPart = (LONGLONG)SE_BASE;
    dev->Se = (PUCHAR)MmMapIoSpaceEx(pa, SE_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = (LONGLONG)WRAP_BASE;
    dev->Wrap = (PUCHAR)MmMapIoSpaceEx(pa, WRAP_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = (LONGLONG)TLMM_BASE;
    dev->Tlmm = (PUCHAR)MmMapIoSpaceEx(pa, TLMM_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    pa.QuadPart = (LONGLONG)GCC_BASE;
    dev->Gcc = (PUCHAR)MmMapIoSpaceEx(pa, GCC_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    LogStr(dev, "  maps: se=0x"); LogHex64(dev, (ULONGLONG)(ULONG_PTR)dev->Se, 16);
    LogStr(dev, " wrap=0x"); LogHex64(dev, (ULONGLONG)(ULONG_PTR)dev->Wrap, 16);
    LogStr(dev, " tlmm=0x"); LogHex64(dev, (ULONGLONG)(ULONG_PTR)dev->Tlmm, 16);
    LogStr(dev, " gcc=0x"); LogHex64(dev, (ULONGLONG)(ULONG_PTR)dev->Gcc, 16);
    LogStr(dev, "\r\n");
    return dev->Se && dev->Wrap && dev->Tlmm && dev->Gcc;
}

static NTSTATUS TbbtStartDevice(PTBDEVEXT dev, PIRP Irp) {
    NTSTATUS st = TbbtForwardSync(dev, Irp);   /* BthMini + BthPort first */
    if (!NT_SUCCESS(st)) {
        LogStr(dev, "[TBBT] lower START_DEVICE failed st=0x");
        LogHex64(dev, (ULONG)st, 8); LogStr(dev, "\r\n");
        LogFlushToFile(dev);
        return st;
    }

    dev->IoLogLeft = 24u;
    LogStr(dev, "=== TB710FU WCN7850 BT BTHX filter (tb710bt.sys) START ===\r\n");
    LogFlushToFile(dev);

    if (!TbbtMapAll(dev)) {
        LogStr(dev, "[TBBT] ERROR: MmMapIoSpaceEx failed\r\n");
        LogFlushToFile(dev);
        TbbtStopHardware(dev);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    /* pinmux first (RTS/CTS/TX/RX on SE6), then the clocks, then the wrapper */
    BOOLEAN pinsOk = TRUE;
    pinsOk &= TbTlmmSetUartPin(dev, GPIO_RTS, TRUE);
    pinsOk &= TbTlmmSetUartPin(dev, GPIO_CTS, TRUE);
    pinsOk &= TbTlmmSetUartPin(dev, GPIO_TX, FALSE);
    pinsOk &= TbTlmmSetUartPin(dev, GPIO_RX, FALSE);
    LogStr(dev, "  pinmux "); LogStr(dev, pinsOk ? "OK" : "SUSPECT");
    LogStr(dev, "\r\n");
    LogFlushToFile(dev);

    if (!TbGccSetFreq(dev, S6_CFG_VAL, S6_M_7P3728M, S6_N_7P3728M, S6_D_7P3728M)) {
        LogStr(dev, "[TBBT] ERROR: GCC S6 clock not 7.3728 MHz / not running\r\n");
        LogFlushToFile(dev);
        TbbtStopHardware(dev);
        return STATUS_UNSUCCESSFUL;
    }
    LogFlushToFile(dev);

    if (!TbWrapSelectUart(dev))
        LogStr(dev, "[TBBT] WARNING: wrapper protocol not UART (continuing)\r\n");
    LogFlushToFile(dev);

    TbSeInit(dev, 7372800u, BT_DEFAULT_BAUD, BT_INIT_OVERSAMPLING, TRUE);
    LogFlushToFile(dev);

    /* RX/TX pump thread must exist before the bring-up (EDL needs RX) */
    __atomic_store_n(&dev->StopThread, 0, __ATOMIC_RELEASE);
    KeInitializeEvent(&dev->StopEvent, NotificationEvent, FALSE);
    KeInitializeEvent(&dev->RxEvent, NotificationEvent, FALSE);
    if (!dev->PowerCbReg) {
        (VOID)PoRegisterPowerSettingCallback(NULL, &kBtGuidConsoleDisplayState, TbDisplayStateCb, dev, &dev->PowerCbReg);
    }

    HANDLE th = NULL;
    st = PsCreateSystemThread(&th, THREAD_ALL_ACCESS, NULL, NULL, NULL, TbRxThread, dev);
    if (NT_SUCCESS(st) && th != NULL) {
        ObReferenceObjectByHandle(th, THREAD_ALL_ACCESS, NULL, KernelMode, &dev->ThreadObject, NULL);
        ZwClose(th);
    } else {
        LogStr(dev, "[TBBT] ERROR: PsCreateSystemThread st=0x");
        LogHex64(dev, (ULONG)st, 8); LogStr(dev, "\r\n");
        LogFlushToFile(dev);
        TbbtStopHardware(dev);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    /* Run controller bring-up asynchronously so PnP START_DEVICE returns
     * immediately without blocking Session0Init/USBXHCI/Wininit. BthPort's
     * initial READ/WRITE_HCI IRPs stay safely queued until ControllerReady=1. */
    KeClearEvent(&dev->BringupDoneEvent);
    LogStr(dev, "[TBBT] launching async bring-up thread\r\n");
    LogFlushToFile(dev);
    HANDLE bth = NULL;
    NTSTATUS bst = PsCreateSystemThread(&bth, THREAD_ALL_ACCESS, NULL, NULL, NULL, TbBringupThreadProc, dev);
    if (NT_SUCCESS(bst) && bth != NULL) {
        ObReferenceObjectByHandle(bth, THREAD_ALL_ACCESS, NULL, KernelMode, &dev->BringupThread, NULL);
        ZwClose(bth);
    } else {
        BOOLEAN ok = TbBringupController(dev);
        if (!ok)
            LogStr(dev, "[TBBT] bring-up INCOMPLETE - device will still answer version/caps\r\n");
        KeSetEvent(&dev->BringupDoneEvent, IO_NO_INCREMENT, FALSE);
        LogFlushToFile(dev);
    }

    __atomic_store_n(&dev->Started, 1, __ATOMIC_RELEASE);
    return STATUS_SUCCESS;
}

static NTSTATUS TbbtDispatchPnp(PDEVICE_OBJECT DevObj, PIRP Irp) {
    PTBDEVEXT dev = (PTBDEVEXT)DevObj->DeviceExtension;
    PIO_STACK_LOCATION sp = IoGetCurrentIrpStackLocation(Irp);
    NTSTATUS st = STATUS_SUCCESS;

    switch (sp->MinorFunction) {
    case IRP_MN_START_DEVICE:
        st = TbbtStartDevice(dev, Irp);
        Irp->IoStatus.Status = st;
        IofCompleteRequest(Irp, IO_NO_INCREMENT);
        return st;

    case IRP_MN_QUERY_STOP_DEVICE:
    case IRP_MN_CANCEL_STOP_DEVICE:
    case IRP_MN_QUERY_REMOVE_DEVICE:
    case IRP_MN_CANCEL_REMOVE_DEVICE:
        Irp->IoStatus.Status = STATUS_SUCCESS;
        IoCopyCurrentIrpStackLocationToNext(Irp);
        return IofCallDriver(dev->LowerDevice, Irp);

    case IRP_MN_STOP_DEVICE:
        TbbtStopHardware(dev);
        Irp->IoStatus.Status = STATUS_SUCCESS;
        IoCopyCurrentIrpStackLocationToNext(Irp);
        return IofCallDriver(dev->LowerDevice, Irp);

    case IRP_MN_SURPRISE_REMOVAL:
        TbbtStopHardware(dev);
        Irp->IoStatus.Status = STATUS_SUCCESS;
        IoCopyCurrentIrpStackLocationToNext(Irp);
        return IofCallDriver(dev->LowerDevice, Irp);

    case IRP_MN_REMOVE_DEVICE:
        TbbtStopHardware(dev);
        Irp->IoStatus.Status = STATUS_SUCCESS;
        IoCopyCurrentIrpStackLocationToNext(Irp);
        st = IofCallDriver(dev->LowerDevice, Irp);
        IoDetachDevice(dev->LowerDevice);
        IoDeleteDevice(DevObj);
        return st;

    default:
        IoCopyCurrentIrpStackLocationToNext(Irp);
        return IofCallDriver(dev->LowerDevice, Irp);
    }
}

static NTSTATUS TbbtForwardPowerSync(PTBDEVEXT dev, PIRP Irp) {
    KEVENT ev;
    KeInitializeEvent(&ev, NotificationEvent, FALSE);
    IoCopyCurrentIrpStackLocationToNext(Irp);
    IoSetCompletionRoutine(Irp, TbbtSyncCompletion, &ev);
    NTSTATUS st = PoCallDriver(dev->LowerDevice, Irp);
    if (st == STATUS_PENDING) {
        KeWaitForSingleObject(&ev, Executive, KernelMode, FALSE, NULL);
        st = Irp->IoStatus.Status;
    }
    return st;
}

static NTSTATUS TbbtDispatchPower(PDEVICE_OBJECT DevObj, PIRP Irp) {
    PTBDEVEXT dev = (PTBDEVEXT)DevObj->DeviceExtension;
    PIO_STACK_LOCATION sp = IoGetCurrentIrpStackLocation(Irp);

    if (__atomic_load_n(&dev->Started, __ATOMIC_ACQUIRE) != 0u &&
        sp->MinorFunction == IRP_MN_SET_POWER &&
        KeGetCurrentIrql() == PASSIVE_LEVEL) {
        /* IO_STACK_LOCATION.Parameters.Power: Type at +0x10 (Arg2), State at +0x18 (Arg3). */
        ULONG pwrType  = (ULONG)(ULONG_PTR)sp->Parameters.Others.Argument2;
        ULONG devState = (ULONG)(ULONG_PTR)sp->Parameters.Others.Argument3;

        if (pwrType == DevicePowerState && devState > PowerDeviceD0) {
            KeWaitForSingleObject(&dev->BringupDoneEvent, Executive, KernelMode, FALSE, NULL);
            if (__atomic_exchange_n(&dev->Suspended, 1, __ATOMIC_ACQ_REL) == 0) {
                __atomic_store_n(&dev->ControllerReady, 0, __ATOMIC_RELEASE);
                KeSetEvent(&dev->RxEvent, IO_NO_INCREMENT, FALSE);
                SleepMs(10);
                if (dev->Se) {
                    TbSeRxCancel(dev);
                    TbSeAbortTx(dev);
                }
                TbbtDrainIrpQueue(&dev->EventRing, &dev->EventIrpQ);
                TbbtDrainIrpQueue(&dev->AclRing, &dev->AclIrpQ);
                TbRingReset(&dev->TxRing);
                TbRingReset(&dev->EventRing);
                TbRingReset(&dev->AclRing);
                LogStr(dev, "[TBBT] suspend -> D"); LogDec(dev, devState - 1u); LogStr(dev, "\r\n");
                LogFlushToFile(dev);
            }
        } else if (pwrType == DevicePowerState && devState == PowerDeviceD0 &&
                   __atomic_load_n(&dev->Suspended, __ATOMIC_ACQUIRE) != 0) {
            NTSTATUS st = TbbtForwardPowerSync(dev, Irp);
            if (NT_SUCCESS(st) && dev->Se && dev->Wrap && dev->Tlmm && dev->Gcc) {
                __atomic_store_n(&dev->SeReconfig, 1, __ATOMIC_RELEASE);
                __atomic_store_n(&dev->Suspended, 0, __ATOMIC_RELEASE);
                KeSetEvent(&dev->RxEvent, IO_NO_INCREMENT, FALSE);
                (VOID)TbTlmmSetUartPin(dev, GPIO_RTS, TRUE);
                (VOID)TbTlmmSetUartPin(dev, GPIO_CTS, TRUE);
                (VOID)TbTlmmSetUartPin(dev, GPIO_TX, FALSE);
                (VOID)TbTlmmSetUartPin(dev, GPIO_RX, FALSE);
                (VOID)TbWrapSelectUart(dev);
                BOOLEAN ok = TbBringupController(dev);
                LogStr(dev, "[TBBT] resume -> D0 ok="); LogDec(dev, ok ? 1u : 0u); LogStr(dev, "\r\n");
                LogFlushToFile(dev);
            } else {
                __atomic_store_n(&dev->Suspended, 0, __ATOMIC_RELEASE);
                KeSetEvent(&dev->RxEvent, IO_NO_INCREMENT, FALSE);
            }
            PoStartNextPowerIrp(Irp);
            Irp->IoStatus.Status = st;
            IofCompleteRequest(Irp, IO_NO_INCREMENT);
            return st;
        }
    }

    PoStartNextPowerIrp(Irp);
    IoCopyCurrentIrpStackLocationToNext(Irp);
    return PoCallDriver(dev->LowerDevice, Irp);
}

static NTSTATUS TbbtDispatchSystemControl(PDEVICE_OBJECT DevObj, PIRP Irp) {
    PTBDEVEXT dev = (PTBDEVEXT)DevObj->DeviceExtension;
    IoCopyCurrentIrpStackLocationToNext(Irp);
    return IofCallDriver(dev->LowerDevice, Irp);
}

static NTSTATUS TbbtDispatchForward(PDEVICE_OBJECT DevObj, PIRP Irp) {
    PTBDEVEXT dev = (PTBDEVEXT)DevObj->DeviceExtension;
    IoCopyCurrentIrpStackLocationToNext(Irp);
    return IofCallDriver(dev->LowerDevice, Irp);
}

static NTSTATUS TbbtAddDevice(PDRIVER_OBJECT DriverObject, PDEVICE_OBJECT PhysicalDeviceObject) {
    PDEVICE_OBJECT fdo = NULL;
    NTSTATUS st = IoCreateDevice(DriverObject, sizeof(TBDEVEXT), NULL,
                                 FILE_DEVICE_BLUETOOTH, FILE_DEVICE_SECURE_OPEN, FALSE, &fdo);
    if (!NT_SUCCESS(st))
        return st;

    PTBDEVEXT dev = (TBDEVEXT *)fdo->DeviceExtension;
    MemZero(dev, sizeof(*dev));
    dev->Fdo = fdo;
    dev->Pdo = PhysicalDeviceObject;
    KeInitializeSpinLock(&dev->LogLock);
    TbRingInit(&dev->TxRing);
    TbRingInit(&dev->EventRing);
    TbRingInit(&dev->AclRing);
    KeInitializeEvent(&dev->StopEvent, NotificationEvent, FALSE);
    KeInitializeEvent(&dev->RxEvent, NotificationEvent, FALSE);
    KeInitializeEvent(&dev->BringupDoneEvent, NotificationEvent, TRUE);
    dev->TxDepth = 16;
    dev->RxDepth = 16;
    dev->TxWidth = 32;

    dev->LowerDevice = IoAttachDeviceToDeviceStack(fdo, PhysicalDeviceObject);
    if (!dev->LowerDevice) {
        IoDeleteDevice(fdo);
        return STATUS_NO_SUCH_DEVICE;
    }

    /* A power-pagable lower stack requires every driver above it to be
     * pagable too; KMDF (BthMini) sets this on its FDO. */
    fdo->Flags |= (dev->LowerDevice->Flags & DO_POWER_PAGABLE);
    fdo->Flags &= ~DO_DEVICE_INITIALIZING;
    return STATUS_SUCCESS;
}

static VOID TbbtUnload(PDRIVER_OBJECT DriverObject) {
    (void)DriverObject;
}

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath) {
    (void)RegistryPath;

    DriverObject->DriverExtension->AddDevice = TbbtAddDevice;
    DriverObject->DriverUnload = TbbtUnload;

    for (ULONG i = 0; i <= IRP_MJ_MAXIMUM_FUNCTION; i++)
        DriverObject->MajorFunction[i] = TbbtDispatchForward;

    DriverObject->MajorFunction[IRP_MJ_CREATE]          = TbbtDispatchCreate;
    DriverObject->MajorFunction[IRP_MJ_CLOSE]           = TbbtDispatchClose;
    DriverObject->MajorFunction[IRP_MJ_DEVICE_CONTROL]  = TbbtDispatchDeviceControl;
    DriverObject->MajorFunction[IRP_MJ_PNP]             = TbbtDispatchPnp;
    DriverObject->MajorFunction[IRP_MJ_POWER]           = TbbtDispatchPower;
    DriverObject->MajorFunction[IRP_MJ_SYSTEM_CONTROL]  = TbbtDispatchSystemControl;

    return STATUS_SUCCESS;
}
