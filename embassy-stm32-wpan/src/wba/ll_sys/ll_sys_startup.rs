#[cfg(feature = "wba-ble")]
use core::cell::UnsafeCell;
#[cfg(feature = "wba-ble")]
use core::sync::atomic::{AtomicBool, Ordering};

#[cfg(feature = "wba-ble")]
use crate::wba::bindings::ble::{BLE_STATUS_FAILED, BLE_STATUS_INVALID_PARAMS, BleStack_Init, BleStack_init_t, tBleStatus};
#[cfg(feature = "wba-ble")]
use crate::wba::bindings::link_layer::{
    ble_buff_hdr_p, hci_dispatch_tbl, hst_cbk, hst_cbk_queue_full, ll_intf_init, ll_intf_rgstr_hst_cbk,
    ll_intf_rgstr_hst_cbk_ll_queue_full,
};
use crate::wba::bindings::link_layer::{
    ll_sys_assert, ll_sys_bg_process_init, ll_sys_config_params, ll_sys_dp_slp_init, ll_sys_status_t,
    ll_sys_status_t_LL_SYS_OK,
};

unsafe extern "C" {
    #[doc = " @brief  get a pointer to the HCI dispatch table.\n\n @param  p_p_dispatch_tbl : [out] pointer to be filled by the address of the HCI dispatch table."]
    pub fn hci_get_dis_tbl(p_p_dispatch_tbl: *mut *const hci_dispatch_tbl);
}

/// BLE status code for success
#[cfg(feature = "wba-ble")]
const BLE_STATUS_SUCCESS: tBleStatus = 0;
#[cfg(feature = "wba-mac")]
use crate::wba::bindings::mac::ST_MAC_preInit;
// /**
//   ******************************************************************************
//   * @file    ll_sys_startup.c
//   * @author  MCD Application Team
//   * @brief   Link Layer IP system interface startup module
//   ******************************************************************************
//   * @attention
//   *
//   * Copyright (c) 2022 STMicroelectronics.
//   * All rights reserved.
//   *
//   * This software is licensed under terms that can be found in the LICENSE file
//   * in the root directory of this software component.
//   * If no LICENSE file comes with this software, it is provided AS-IS.
//   *
//   ******************************************************************************
//   */
//
// #include "ll_fw_config.h"
// #include "ll_sys.h"
// #include "ll_intf.h"
// #include "ll_sys_startup.h"
// #include "common_types.h"
// #if defined(MAC)
// #ifndef OPENTHREAD_CONFIG_FILE
// /* Projects with MAC Layer (i.e. 15.4 except Thread) */
// #include "st_mac_802_15_4_sap.h"
// #endif /* OPENTHREAD_CONFIG_FILE */
// #endif /* MAC */
//

#[allow(dead_code)]
/**
 * @brief  Missed HCI event flag
 */
static mut MISSED_HCI_EVENT_FLAG: u8 = 0;

static mut IS_LL_INITIALIZED: u8 = 0;

// static void ll_sys_dependencies_init(void);
// #if SUPPORT_BLE

#[cfg(feature = "wba-ble")]
#[allow(dead_code)]
unsafe extern "C" fn ll_sys_event_missed_cb(_ptr_evnt_hdr: ble_buff_hdr_p) {
    MISSED_HCI_EVENT_FLAG = 1;
}

// ll_sys_ble_cntrl_init is called by BleStack_Init from the library.
// We must provide this function as it's expected as a callback.

#[cfg(feature = "wba-ble")]
/**
 * @brief  Initialize the Link Layer IP BLE controller
 *
 * This function is called by BleStack_Init internally.
 */
#[unsafe(no_mangle)]
pub unsafe extern "C" fn ll_sys_ble_cntrl_init(
    host_callback: hst_cbk,
    event_missed_callback: hst_cbk_queue_full,
    num_sm_needed: u8,
    ll_memory_buffer: *mut i8,
    ll_memory_buffer_size: u16,
    supported_feature: u32,
) {
    trace!("ll_sys_ble_cntrl_init: starting");

    let p_hci_dis_tbl: *const hci_dispatch_tbl = core::ptr::null();

    hci_get_dis_tbl(&p_hci_dis_tbl as *const *const _ as *mut *const _);

    trace!("ll_sys_ble_cntrl_init: hci_get_dis_tbl done");

    ll_intf_init(
        p_hci_dis_tbl,
        num_sm_needed,
        ll_memory_buffer,
        ll_memory_buffer_size,
        supported_feature,
    );

    trace!("ll_sys_ble_cntrl_init: ll_intf_init done");

    ll_sys_dependencies_init();

    trace!("ll_sys_ble_cntrl_init: ll_sys_dependencies_init done");

    ll_intf_rgstr_hst_cbk(host_callback);

    trace!("ll_sys_ble_cntrl_init: ll_intf_rgstr_hst_cbk done");

    let missed_cb = event_missed_callback.or(Some(ll_sys_event_missed_cb));
    ll_intf_rgstr_hst_cbk_ll_queue_full(missed_cb);

    trace!("ll_sys_ble_cntrl_init: ll_intf_rgstr_hst_cbk_ll_queue_full done");
}

#[cfg(feature = "wba-ble")]
#[unsafe(no_mangle)]
pub unsafe extern "C" fn ll_sys_handle_missed_event_cb(length: u16, _data: *mut u8) {
    warn!("ll_sys_handle_missed_event_cb: dropped event ({} bytes)", length);
}

// NOTE: init_ble_link_layer and init_ble_link_layer_minimal have been removed.
// Use init_ble_stack() instead, which uses BleStack_Init for proper initialization.

// ========================================================================
// BleStack_Init based initialization (recommended approach)
// ========================================================================

/// ST's `BLE_OPTIONS_*` flags for [`BleStackConfig::options`] (`ble_defs.h`).
#[cfg(feature = "wba-ble")]
#[allow(dead_code)]
pub mod ble_options {
    /// Link Layer only: brings up no host stack, so GAP and GATT commands are
    /// all rejected with 0x0C. Never set this for a GAP application.
    pub const LL_ONLY: u32 = 0x0000_0001;
    pub const NO_SVC_CHANGE_DESC: u32 = 0x0000_0002;
    pub const DEV_NAME_READ_ONLY: u32 = 0x0000_0004;
    /// Switches the stack to extended advertising, which *disables* the legacy
    /// advertising commands. Do not set this: this crate only wraps the legacy
    /// ones (`aci_gap_set_discoverable` and
    /// `aci_gap_set_undirected_connectable`), and both are rejected with 0x0C
    /// while it is on. Enabling it would require wrapping
    /// `aci_gap_adv_set_configuration` / `aci_gap_adv_set_enable` instead.
    pub const EXTENDED_ADV: u32 = 0x0000_0008;
    pub const CS_ALGO_2: u32 = 0x0000_0010;
    pub const REDUCED_DB_IN_NVM: u32 = 0x0000_0020;
    pub const GATT_CACHING: u32 = 0x0000_0040;
    pub const POWER_CLASS_1: u32 = 0x0000_0080;
    pub const APPEARANCE_WRITABLE: u32 = 0x0000_0100;
    pub const ENHANCED_ATT: u32 = 0x0000_0200;
    pub const NO_NRPA_TIMEOUT: u32 = 0x0000_0400;
    pub const CIS: u32 = 0x0001_0000;
    pub const BIS: u32 = 0x0002_0000;
    pub const PAWR: u32 = 0x0004_0000;
    pub const CHAN_SOUNDING: u32 = 0x0008_0000;
}

/// Configuration for ST's WBA BLE stack (`BleStack_Init`).
///
/// Use [`BleStackConfig::DEFAULT`] with struct update syntax to override only
/// the settings your application needs, then allocate matching static storage
/// with [`crate::ble_stack_buffers!`]:
///
/// ```no_run
/// use embassy_stm32_wpan::{BleStackConfig, ble_stack_buffers};
///
/// const BLE_CFG: BleStackConfig = BleStackConfig {
///     att_mtu_max: 512,
///     num_gatt_attributes: 120,
///     num_gatt_services: 16,
///     att_value_array_size: 2048,
///     ..BleStackConfig::DEFAULT
/// };
///
/// let buffers = ble_stack_buffers!(BLE_CFG);
/// ```
#[cfg(feature = "wba-ble")]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct BleStackConfig {
    /// Maximum number of simultaneous BLE connections.
    ///
    /// If greater than `MAX_CONNECTIONS` (default `4`), construct `HCI` with
    /// `HCI::new_with_config_and_max_connections` so all connections are
    /// tracked in `HCI::connections`.
    pub num_link: u8,
    /// Maximum number of simultaneous Link Layer state machines (`1..=20`, must be `>= num_link`).
    /// Needs one per ACL connection plus active advertising/scanning/initiating roles.
    pub num_state_machines: u8,
    /// Maximum ATT MTU size.
    pub att_mtu_max: u16,
    /// Number of GATT attribute records (characteristics, declarations, descriptors).
    pub num_gatt_attributes: u16,
    /// Number of GATT services.
    pub num_gatt_services: u16,
    /// GATT attribute value array size in bytes.
    pub att_value_array_size: u16,
    /// Prepare write list size (default matches `BLE_PREP_WRITE_X_ATT(512) = DIVC(512, 18) * 2 = 58`).
    pub prepare_write_list_size: u8,
    /// Memory block count margin.
    pub mblock_count_margin: u16,
    /// Maximum number of L2CAP CoC channels.
    pub coc_nbr_max: u8,
    /// Maximum L2CAP CoC MPS (CubeWBA 1.11.0 minimum is 23 when CoC is unused).
    pub coc_mps_max: u16,
    /// Maximum number of L2CAP CoC initiators.
    pub coc_initiator_nbr_max: u8,
    /// Number of additional EATT bearers per link.
    pub eatt_bearer_per_link: u8,
    /// NVM cache maximum size in 64-bit (`u64`) words. Must be `>= 1`.
    pub nvm_size_max: u16,
    /// Host event FIFO size in bytes.
    ///
    /// The host stack queues its events here, and it is not optional: every ST
    /// application sets it (512 bytes at the low end, and 1536 in
    /// `BLE_p2pServer_Ext`, which this mirrors). Passing a null buffer leaves the
    /// host with nowhere to queue events, and the full stack then rejects
    /// `aci_gap_set_discoverable` with 0x0C (HCI_COMMAND_DISALLOWED).
    pub host_event_buf_size: usize,
    /// ST `BLE_OPTIONS_*` bitmask (see [`ble_options`]).
    ///
    /// Defaults to `ble_options::LL_ONLY` with `ble-stack-llo` and
    /// `ble_options::DEV_NAME_READ_ONLY` otherwise.
    ///
    /// Note: setting `EXTENDED_ADV` disables the legacy advertising commands
    /// this crate wraps, and setting `LL_ONLY` without the link-layer-only
    /// stack disables GAP/GATT commands.
    pub options: u32,
    /// ST `BLE_DEBUG_*` bitmask (defaults to `0x10`, `BLE_DEBUG_RAND_ADDR_INIT`).
    pub debug: u32,
}

#[cfg(feature = "wba-ble")]
impl BleStackConfig {
    /// Default BLE stack configuration matching the built-in `ble_config` constants.
    pub const DEFAULT: Self = Self {
        num_link: 2,
        num_state_machines: 4,
        att_mtu_max: 247,
        num_gatt_attributes: 68,
        num_gatt_services: 8,
        att_value_array_size: 1344,
        prepare_write_list_size: 58,
        mblock_count_margin: 0x15, // 21
        coc_nbr_max: 0,
        coc_mps_max: 23,
        coc_initiator_nbr_max: 0,
        eatt_bearer_per_link: 0,
        nvm_size_max: 256,
        host_event_buf_size: 1536,
        options: if cfg!(feature = "ble-stack-llo") {
            ble_options::LL_ONLY
        } else {
            ble_options::DEV_NAME_READ_ONLY
        },
        debug: 0x10, // BLE_DEBUG_RAND_ADDR_INIT - required for random address support
    };

    /// Host event FIFO length in `u16` units, which is how the stack counts it.
    pub const fn host_event_fifo_len(&self) -> usize {
        ble_config::divc(self.host_event_buf_size, 2)
    }

    /// Calculate `MBLOCK_COUNT` based on `ble_bufsize.h` formula.
    pub const fn mblock_count(&self) -> usize {
        let pw = self.prepare_write_list_size as usize;
        let mtu = self.att_mtu_max as usize;
        let n_link = self.num_link as usize;
        let margin = self.mblock_count_margin as usize;

        let mem_blocks = ble_config::mem_block_x_mtu(mtu, n_link);
        let secure_conn_min = 4;
        let max_blocks = if mem_blocks > secure_conn_min {
            mem_blocks
        } else {
            secure_conn_min
        };

        pw + max_blocks + margin
    }

    /// Calculate GATT buffer size using `BLE_TOTAL_BUFFER_SIZE_GATT` macro formula.
    pub const fn gatt_buffer_size(&self) -> usize {
        let att_val_size = self.att_value_array_size as usize;
        let num_attr = self.num_gatt_attributes as usize;
        let num_serv = self.num_gatt_services as usize;

        // Align att_value_array_size to 4-byte boundary.
        let aligned_att_val = if att_val_size == 0 {
            0
        } else {
            ((att_val_size - 1) | 3) + 1
        };

        aligned_att_val + (40 * num_attr) + (48 * num_serv)
    }

    /// Calculate dynamic allocation buffer size using `BLE_TOTAL_BUFFER_SIZE` macro formula.
    pub const fn dyn_alloc_buffer_size(&self) -> usize {
        let n_link = self.num_link as usize;
        let mblocks = self.mblock_count();

        16 + ble_config::BLE_FIXED_BUFFER_SIZE_BYTES
            + (ble_config::BLE_PER_LINK_SIZE_BYTES * n_link)
            + ((ble_config::BLE_MEM_BLOCK_SIZE + 8) * mblocks)
    }

    /// Calculate Link Layer RAM buffer size using `BLE_LL_BUFFER_SIZE` from `ble_bufsize.h`.
    pub const fn ll_buffer_size(&self) -> usize {
        ble_config::ll_buffer_size_for(self.num_state_machines, self.options)
    }
}

#[cfg(feature = "wba-ble")]
impl Default for BleStackConfig {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// BLE stack configuration parameters (default values).
#[cfg(feature = "wba-ble")]
pub mod ble_config {
    use super::{BleStackConfig, ble_options};

    /// Maximum number of simultaneous Link Layer state machines (`1..=20`, must be `>= num_link`).
    /// Needs one per ACL connection plus active advertising/scanning/initiating roles.
    pub const CFG_BLE_NUM_STATE_MACHINES: u8 = BleStackConfig::DEFAULT.num_state_machines;
    /// NVM maximum size (in 64-bit words)
    pub const CFG_BLE_NVM_SIZE_MAX: u16 = BleStackConfig::DEFAULT.nvm_size_max;

    /// Host event FIFO length in `u16` units, which is how the stack counts it.
    pub const fn host_event_fifo_len() -> usize {
        BleStackConfig::DEFAULT.host_event_fifo_len()
    }

    /// Default BLE options (see [`BleStackConfig::options`]).
    pub const CFG_BLE_OPTIONS: u32 = BleStackConfig::DEFAULT.options;

    // Memory block size (from ble_bufsize.h)
    pub(super) const BLE_MEM_BLOCK_SIZE: usize = 32;
    // Fixed buffer size for full stack (from ble_bufsize.h)
    pub(super) const BLE_FIXED_BUFFER_SIZE_BYTES: usize = 516;
    // Per-link size for full stack (from ble_bufsize.h)
    pub(super) const BLE_PER_LINK_SIZE_BYTES: usize = 192;

    /// Helper: divide and round up
    pub(super) const fn divc(a: usize, b: usize) -> usize {
        (a + b - 1) / b
    }

    /// Calculate memory blocks for TX
    const fn mem_block_x_tx(mtu: usize) -> usize {
        divc(mtu + 4, BLE_MEM_BLOCK_SIZE) + 1
    }

    /// Calculate memory blocks for PTX (parallel TX)
    const fn mem_block_x_ptx(n_link: usize) -> usize {
        n_link // Full stack
    }

    /// Calculate memory blocks for RX
    const fn mem_block_x_rx(mtu: usize, n_link: usize) -> usize {
        (divc(mtu + 4, BLE_MEM_BLOCK_SIZE) + 2) * n_link + 1
    }

    /// Calculate total memory blocks needed
    pub(super) const fn mem_block_x_mtu(mtu: usize, n_link: usize) -> usize {
        mem_block_x_tx(mtu) + mem_block_x_ptx(n_link) + mem_block_x_rx(mtu, n_link)
    }

    /// Calculate GATT buffer size using BLE_TOTAL_BUFFER_SIZE_GATT macro formula
    /// Formula: ((((att_value_array_size) - 1) | 3) + 1) + (40 * num_gatt_attributes) + (48 * num_gatt_services)
    pub const fn gatt_buffer_size() -> usize {
        BleStackConfig::DEFAULT.gatt_buffer_size()
    }

    /// Calculate dynamic allocation buffer size using BLE_TOTAL_BUFFER_SIZE macro formula
    /// Formula: 16 + BLE_FIXED_BUFFER_SIZE_BYTES + (BLE_PER_LINK_SIZE_BYTES * n_link) + ((BLE_MEM_BLOCK_SIZE + 8) * mblocks_count)
    pub const fn dyn_alloc_buffer_size() -> usize {
        BleStackConfig::DEFAULT.dyn_alloc_buffer_size()
    }

    /// Per-profile Link Layer buffer sizing constants (from CubeWBA 1.11.0 `ble_bufsize.h` for WBA5/WBA6).
    struct LlMemSizes {
        static_size: usize,
        per_sm_size: usize,
        ext_adv: usize,
        iso_common: usize,
        iso_cis: usize,
        iso_bis: usize,
    }

    impl LlMemSizes {
        const ZERO: Self = Self {
            static_size: 0,
            per_sm_size: 0,
            ext_adv: 0,
            iso_common: 0,
            iso_cis: 0,
            iso_bis: 0,
        };

        const FULL: Self = Self {
            static_size: 1872,
            per_sm_size: 928,
            ext_adv: 1236,
            iso_common: 5536,
            iso_cis: 96,
            iso_bis: 1512,
        };
    }

    const LL_MEM: LlMemSizes = if cfg!(feature = "linklayer-ble-full") {
        LlMemSizes::FULL
    } else if cfg!(feature = "linklayer-ble-basic-plus") {
        LlMemSizes {
            static_size: 1668,
            per_sm_size: 776,
            ext_adv: 1236,
            ..LlMemSizes::ZERO
        }
    } else if cfg!(feature = "linklayer-ble-basic") {
        LlMemSizes {
            static_size: 1376,
            per_sm_size: 668,
            ..LlMemSizes::ZERO
        }
    } else if cfg!(feature = "linklayer-ble-peripheral-only") {
        LlMemSizes {
            static_size: 1204,
            per_sm_size: 668,
            ..LlMemSizes::ZERO
        }
    } else {
        LlMemSizes::FULL
    };

    pub(super) const fn ll_buffer_size_for(num_state_machines: u8, opts: u32) -> usize {
        const STATIC_MARGIN: usize = 8;
        const PER_SM_MARGIN: usize = 8;

        let n_sm = num_state_machines as usize;

        (LL_MEM.static_size + STATIC_MARGIN)
            + ((LL_MEM.per_sm_size + PER_SM_MARGIN) * n_sm)
            + if (opts & ble_options::EXTENDED_ADV) != 0 {
                LL_MEM.ext_adv
            } else {
                0
            }
            + if (opts & ble_options::CIS) != 0 {
                LL_MEM.iso_cis
            } else {
                0
            }
            + if (opts & ble_options::BIS) != 0 {
                LL_MEM.iso_bis
            } else {
                0
            }
            + if (opts & (ble_options::CIS | ble_options::BIS)) != 0 {
                LL_MEM.iso_common
            } else {
                0
            }
    }

    /// Calculate Link Layer RAM buffer size using `BLE_LL_BUFFER_SIZE` from `ble_bufsize.h`.
    pub const fn ll_buffer_size() -> usize {
        ll_buffer_size_for(CFG_BLE_NUM_STATE_MACHINES, CFG_BLE_OPTIONS)
    }
}

#[cfg(feature = "wba-ble")]
#[repr(align(4))]
struct Aligned4<T>(T);

#[cfg(feature = "wba-ble")]
#[repr(align(8))]
struct Aligned8<T>(T);

/// Static backing storage for custom [`BleStackConfig`] buffers.
///
/// Normally constructed via [`crate::ble_stack_buffers!`] so the storage lives
/// directly in `.bss` with sizes computed from your `const BleStackConfig`.
#[cfg(feature = "wba-ble")]
pub struct BleStackBufferStorage<
    const DYN: usize,
    const GATT: usize,
    const NVM: usize,
    const EVT: usize,
    const LL: usize,
> {
    in_use: AtomicBool,
    dyn_alloc: UnsafeCell<Aligned4<[u8; DYN]>>,
    gatt: UnsafeCell<Aligned4<[u8; GATT]>>,
    nvm_cache: UnsafeCell<Aligned8<[u64; NVM]>>,
    host_event_fifo: UnsafeCell<Aligned4<[u16; EVT]>>,
    ll: UnsafeCell<Aligned4<[u8; LL]>>,
}

#[cfg(feature = "wba-ble")]
unsafe impl<const DYN: usize, const GATT: usize, const NVM: usize, const EVT: usize, const LL: usize> Sync
    for BleStackBufferStorage<DYN, GATT, NVM, EVT, LL>
{
}

#[cfg(feature = "wba-ble")]
impl<const DYN: usize, const GATT: usize, const NVM: usize, const EVT: usize, const LL: usize>
    BleStackBufferStorage<DYN, GATT, NVM, EVT, LL>
{
    /// Create zero-initialized buffer storage.
    pub const fn new() -> Self {
        Self {
            in_use: AtomicBool::new(false),
            dyn_alloc: UnsafeCell::new(Aligned4([0u8; DYN])),
            gatt: UnsafeCell::new(Aligned4([0u8; GATT])),
            nvm_cache: UnsafeCell::new(Aligned8([0u64; NVM])),
            host_event_fifo: UnsafeCell::new(Aligned4([0u16; EVT])),
            ll: UnsafeCell::new(Aligned4([0u8; LL])),
        }
    }

    /// Return a type-erased [`BleStackBuffers`] handle referencing this storage.
    ///
    /// Exclusivity is enforced at runtime when initializing the BLE stack and
    /// released on [`crate::Controller`] drop.
    pub fn buffers(&'static self) -> BleStackBuffers {
        BleStackBuffers {
            in_use: Some(&self.in_use),
            dyn_alloc: (unsafe { (*self.dyn_alloc.get()).0.as_mut_ptr() }, DYN),
            gatt: (unsafe { (*self.gatt.get()).0.as_mut_ptr() }, GATT),
            nvm_cache: (unsafe { (*self.nvm_cache.get()).0.as_mut_ptr() }, NVM),
            host_event_fifo: (unsafe { (*self.host_event_fifo.get()).0.as_mut_ptr() }, EVT),
            ll: (unsafe { (*self.ll.get()).0.as_mut_ptr() }, LL),
        }
    }
}

/// Type-erased handle to static, properly aligned BLE stack buffers.
///
/// Created via [`crate::ble_stack_buffers!`] or [`BleStackBufferStorage::buffers`].
#[cfg(feature = "wba-ble")]
#[derive(Clone, Copy)]
pub struct BleStackBuffers {
    in_use: Option<&'static AtomicBool>,
    dyn_alloc: (*mut u8, usize),
    gatt: (*mut u8, usize),
    nvm_cache: (*mut u64, usize),
    host_event_fifo: (*mut u16, usize),
    ll: (*mut u8, usize),
}

#[cfg(feature = "wba-ble")]
unsafe impl Send for BleStackBuffers {}

#[cfg(feature = "wba-ble")]
impl BleStackBuffers {
    unsafe fn clear(&self) {
        core::ptr::write_bytes(self.dyn_alloc.0, 0, self.dyn_alloc.1);
        core::ptr::write_bytes(self.gatt.0, 0, self.gatt.1);
        core::ptr::write_bytes(self.nvm_cache.0, 0, self.nvm_cache.1);
        core::ptr::write_bytes(self.host_event_fifo.0, 0, self.host_event_fifo.1);
        core::ptr::write_bytes(self.ll.0, 0, self.ll.1);
    }

    fn release(&self) {
        if let Some(in_use) = self.in_use {
            in_use.store(false, Ordering::Release);
        }
    }
}

/// Allocate static `.bss` backing buffers sized for a `const BleStackConfig`.
///
/// Returns a [`BleStackBuffers`] handle that can be passed to
/// `HCI::new_with_config` or `Controller::new_with_config`. The same handle can
/// be reused across `deinit()` cycles; concurrent use is rejected at runtime.
#[cfg(feature = "wba-ble")]
#[macro_export]
macro_rules! ble_stack_buffers {
    ($cfg:expr) => {{
        const _BLE_STACK_CFG: $crate::BleStackConfig = $cfg;
        static STORAGE: $crate::BleStackBufferStorage<
            { _BLE_STACK_CFG.dyn_alloc_buffer_size() },
            { _BLE_STACK_CFG.gatt_buffer_size() },
            { _BLE_STACK_CFG.nvm_size_max as usize },
            { _BLE_STACK_CFG.host_event_fifo_len() },
            { _BLE_STACK_CFG.ll_buffer_size() },
        > = $crate::BleStackBufferStorage::new();
        STORAGE.buffers()
    }};
}

/// Currently active BLE stack buffers, cleared on [`reset_ble_stack`].
///
/// Stored separately from `ble_buffers` so applications that exclusively use
/// [`init_ble_stack_with_config`] let the linker discard the default static
/// buffers.
#[cfg(feature = "wba-ble")]
static mut ACTIVE_BUFFERS: Option<BleStackBuffers> = None;

/// Static default buffers for [`init_ble_stack`].
#[cfg(feature = "wba-ble")]
mod ble_buffers {
    use super::ble_config;

    /// Dynamic allocation buffer for BLE stack
    #[repr(align(4))]
    pub struct DynAllocBuffer(pub [u8; ble_config::dyn_alloc_buffer_size()]);

    /// GATT buffer
    #[repr(align(4))]
    pub struct GattBuffer(pub [u8; ble_config::gatt_buffer_size()]);

    /// NVM cache buffer — CFG_BLE_NVM_SIZE_MAX is in u64 word units, not bytes
    #[repr(align(8))]
    pub struct NvmCacheBuffer(pub [u64; ble_config::CFG_BLE_NVM_SIZE_MAX as usize]);

    /// Host event FIFO, in u16 units (see [`ble_config::host_event_fifo_len`]).
    #[repr(align(4))]
    pub struct HostEventBuffer(pub [u16; ble_config::host_event_fifo_len()]);

    /// Link Layer RAM buffer (CubeWBA 1.11.0 dynamic LL allocation; must be 32-bit aligned).
    #[repr(align(4))]
    pub struct LlBuffer(pub [u8; ble_config::ll_buffer_size()]);

    pub static mut DYN_ALLOC_BUFFER: DynAllocBuffer = DynAllocBuffer([0u8; ble_config::dyn_alloc_buffer_size()]);
    pub static mut GATT_BUFFER: GattBuffer = GattBuffer([0u8; ble_config::gatt_buffer_size()]);
    pub static mut NVM_CACHE_BUFFER: NvmCacheBuffer = NvmCacheBuffer([0u64; ble_config::CFG_BLE_NVM_SIZE_MAX as usize]);
    pub static mut HOST_EVENT_BUFFER: HostEventBuffer = HostEventBuffer([0u16; ble_config::host_event_fifo_len()]);
    pub static mut LL_BUFFER: LlBuffer = LlBuffer([0u8; ble_config::ll_buffer_size()]);
}

#[cfg(feature = "wba-ble")]
/// Initialize the BLE stack with default configuration and static buffers.
///
/// This is the recommended initialization method as it properly sets up
/// all memory management and internal state before calling ll_intf_init.
///
/// Returns Ok(()) on success, Err with status code on failure.
pub fn init_ble_stack() -> Result<(), u8> {
    let buffers = unsafe {
        BleStackBuffers {
            in_use: None,
            dyn_alloc: (
                ble_buffers::DYN_ALLOC_BUFFER.0.as_mut_ptr(),
                ble_buffers::DYN_ALLOC_BUFFER.0.len(),
            ),
            gatt: (
                ble_buffers::GATT_BUFFER.0.as_mut_ptr(),
                ble_buffers::GATT_BUFFER.0.len(),
            ),
            nvm_cache: (
                ble_buffers::NVM_CACHE_BUFFER.0.as_mut_ptr(),
                ble_buffers::NVM_CACHE_BUFFER.0.len(),
            ),
            host_event_fifo: (
                ble_buffers::HOST_EVENT_BUFFER.0.as_mut_ptr(),
                ble_buffers::HOST_EVENT_BUFFER.0.len(),
            ),
            ll: (
                ble_buffers::LL_BUFFER.0.as_mut_ptr(),
                ble_buffers::LL_BUFFER.0.len(),
            ),
        }
    };
    init_ble_stack_with_config(&BleStackConfig::DEFAULT, buffers)
}

#[cfg(feature = "wba-ble")]
/// Initialize the BLE stack with a custom [`BleStackConfig`] and caller-provided
/// [`BleStackBuffers`].
///
/// Validates buffer sizes and parameter ranges before calling `BleStack_Init`.
/// Returns `Ok(())` on success or `Err(status)` on validation or stack failure.
pub fn init_ble_stack_with_config(config: &BleStackConfig, buffers: BleStackBuffers) -> Result<(), u8> {
    use crate::wba::linklayer_plat::LINKLAYER_PLAT_ClockInit;

    let req_dyn = config.dyn_alloc_buffer_size();
    let req_gatt = config.gatt_buffer_size();
    let req_nvm = config.nvm_size_max as usize;
    let req_evt = config.host_event_fifo_len();
    let req_ll = config.ll_buffer_size();
    let mblocks = config.mblock_count();

    let Some(max_add_eatt_bearers) = config.eatt_bearer_per_link.checked_mul(config.num_link) else {
        error!("init_ble_stack: max_add_eatt_bearers overflows u8");
        return Err(BLE_STATUS_INVALID_PARAMS as u8);
    };

    if config.nvm_size_max == 0
        || config.num_state_machines == 0
        || config.num_state_machines < config.num_link
        || buffers.dyn_alloc.1 < req_dyn
        || buffers.gatt.1 < req_gatt
        || buffers.nvm_cache.1 < req_nvm
        || buffers.host_event_fifo.1 < req_evt
        || buffers.ll.1 < req_ll
        || mblocks > u16::MAX as usize
        || req_evt > u16::MAX as usize
        || req_ll > u16::MAX as usize
        || buffers.dyn_alloc.1 > u32::MAX as usize
        || buffers.gatt.1 > u32::MAX as usize
    {
        error!(
            "init_ble_stack: invalid config or undersized buffers (dyn={}/{}, gatt={}/{}, nvm={}/{}, evt={}/{}, ll={}/{}, links={}, sm={})",
            buffers.dyn_alloc.1,
            req_dyn,
            buffers.gatt.1,
            req_gatt,
            buffers.nvm_cache.1,
            req_nvm,
            buffers.host_event_fifo.1,
            req_evt,
            buffers.ll.1,
            req_ll,
            config.num_link,
            config.num_state_machines
        );
        return Err(BLE_STATUS_INVALID_PARAMS as u8);
    }

    if let Some(in_use) = buffers.in_use {
        if in_use
            .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
            .is_err()
        {
            error!("init_ble_stack: BleStackBuffers already in use");
            return Err(BLE_STATUS_FAILED as u8);
        }
    }

    info!("init_ble_stack: starting BLE stack initialization");

    {
        debug!("init_ble_stack: buffer sizes:");
        debug!("  DYN_ALLOC_BUFFER: {} bytes", buffers.dyn_alloc.1);
        debug!("  GATT_BUFFER: {} bytes", buffers.gatt.1);
        debug!("  LL_BUFFER: {} bytes", buffers.ll.1);
        debug!("  mblockCount: {}", mblocks);
        debug!("  numOfLinks: {}", config.num_link);
        debug!("  llSmNum: {}", config.num_state_machines);
        debug!("  attMtu: {}", config.att_mtu_max);
    }

    unsafe {
        ACTIVE_BUFFERS = Some(buffers);

        // 1. Enable radio clock first
        LINKLAYER_PLAT_ClockInit();

        trace!("init_ble_stack: clock init done");

        // 1b. Pre-load any previously persisted bond data from flash into the
        // NVM cache so the BLE stack can restore bonds from a prior session.
        // Link-Layer-Only builds have no ST host/security database, so that blob
        // is meaningless there (Trouble owns bonds and resolving list) -- skip it
        // so the LL is not handed a full-stack host blob to parse.
        #[cfg(not(feature = "ble-stack-llo"))]
        {
            let cache_bytes = core::slice::from_raw_parts_mut(buffers.nvm_cache.0 as *mut u8, req_nvm * 8);
            let loaded = crate::wba::linklayer_plat::load_nvm_from_flash(cache_bytes);
            if loaded > 0 {
                info!("init_ble_stack: restored {} bytes of bond data from flash", loaded);
            }
        }

        // Register the NVM cache buffer so BLEPLAT_NvmStore writes the whole buffer.
        crate::wba::linklayer_plat::register_nvm_cache(buffers.nvm_cache.0, req_nvm);

        // 2. Prepare BleStack_init_t structure
        let init_params = BleStack_init_t {
            bleStartRamAddress: buffers.dyn_alloc.0,
            total_buffer_size: buffers.dyn_alloc.1 as u32,
            nvm_cache_buffer: buffers.nvm_cache.0,
            nvm_cache_size: config.nvm_size_max - 1,
            nvm_cache_max_size: config.nvm_size_max,
            bleStartRamAddress_GATT: buffers.gatt.0,
            total_buffer_size_GATT: buffers.gatt.1 as u32,
            gatt_long_write_buffer: core::ptr::null_mut(),
            extra_data_buffer: core::ptr::null_mut(),
            extra_data_buffer_size: 0,
            host_event_fifo_buffer: buffers.host_event_fifo.0,
            host_event_fifo_buffer_size: req_evt as u16,
            ll_buffer: buffers.ll.0,
            ll_buffer_size: req_ll as u16,
            ll_sm_num: config.num_state_machines,
            numAttrRecord: config.num_gatt_attributes,
            numAttrServ: config.num_gatt_services,
            attrValueArrSize: config.att_value_array_size,
            numOfLinks: config.num_link,
            prWriteListSize: config.prepare_write_list_size,
            mblockCount: mblocks as u16,
            max_add_eatt_bearers,
            attMtu: config.att_mtu_max,
            max_coc_mps: config.coc_mps_max,
            max_coc_nbr: config.coc_nbr_max,
            max_coc_initiator_nbr: config.coc_initiator_nbr_max,
            options: config.options,
            debug: config.debug,
        };

        trace!("init_ble_stack: calling BleStack_Init");

        // 3. Initialize the BLE stack
        let status: tBleStatus = BleStack_Init(&init_params);

        if status != BLE_STATUS_SUCCESS {
            ACTIVE_BUFFERS = None;
            buffers.release();
            error!("init_ble_stack: BleStack_Init failed with status 0x{:02X}", status);
            return Err(status);
        }

        trace!("init_ble_stack: BleStack_Init succeeded");

        // Note: ll_sys_dependencies_init() is already called by ll_sys_ble_cntrl_init()
        // which is invoked internally by BleStack_Init(). No need to call it again here.

        info!("init_ble_stack: BLE stack initialized successfully");
    }

    Ok(())
}
// #endif /* SUPPORT_BLE */
// #if defined(MAC)
// #ifndef OPENTHREAD_CONFIG_FILE
#[cfg(feature = "wba-mac")]
/**
 * @brief  Initialize the Link Layer IP 802.15.4 MAC controller
 * @param  None
 * @retval None
 */
#[unsafe(no_mangle)]
unsafe extern "C" fn ll_sys_mac_cntrl_init() {
    ST_MAC_preInit();
    ll_sys_dependencies_init();
}
// #endif /* OPENTHREAD_CONFIG_FILE */
// #endif /* MAC */
/**
 * @brief  Start the Link Layer IP in OpenThread configuration
 * @param  None
 * @retval None
 */
#[unsafe(no_mangle)]
unsafe extern "C" fn ll_sys_thread_init() {
    ll_sys_dependencies_init();
}

/**
 * @brief  Initialize the Link Layer resources for startup.
 *         This includes: - Deep Sleep feature resources
 *                        - Link Layer background task
 * @param  None
 * @retval None
 */
unsafe fn ll_sys_dependencies_init() {
    let dp_slp_status: ll_sys_status_t;

    trace!("ll_sys_dependencies_init: starting");

    /* Ensure Link Layer resources are created only once */
    if IS_LL_INITIALIZED == 1 {
        trace!("ll_sys_dependencies_init: already initialized");
        return;
    }
    IS_LL_INITIALIZED = 1;

    /* Deep sleep feature initialization */
    trace!("ll_sys_dependencies_init: calling ll_sys_dp_slp_init");
    dp_slp_status = ll_sys_dp_slp_init();
    trace!(
        "ll_sys_dependencies_init: ll_sys_dp_slp_init done, status={}",
        dp_slp_status
    );
    ll_sys_assert((dp_slp_status == ll_sys_status_t_LL_SYS_OK) as u8);

    /* Background task initialization */

    trace!("ll_sys_dependencies_init: calling ll_sys_bg_process_init");
    ll_sys_bg_process_init();
    trace!("ll_sys_dependencies_init: ll_sys_bg_process_init done");

    /* Link Layer user parameters application */

    trace!("ll_sys_dependencies_init: calling ll_sys_config_params");
    ll_sys_config_params();
    trace!("ll_sys_dependencies_init: ll_sys_config_params done");

    crate::wba::linklayer_plat::enable_low_power_hooks();
}

/// Reset all BLE host stack state so that `init_ble_stack()` can safely run again.
///
/// Zeros the static memory buffers passed to `BleStack_Init()` and resets
/// `IS_LL_INITIALIZED` so `ll_sys_dependencies_init()` re-registers the link
/// layer background task on the next call. Must only be called after the BLE
/// controller has been reset via `HCI_Reset`.
#[cfg(feature = "wba-ble")]
pub fn reset_ble_stack() {
    crate::wba::linklayer_plat::disable_low_power_hooks();
    unsafe {
        IS_LL_INITIALIZED = 0;
        if let Some(buffers) = ACTIVE_BUFFERS.take() {
            buffers.clear();
            buffers.release();
        }
    }
}
