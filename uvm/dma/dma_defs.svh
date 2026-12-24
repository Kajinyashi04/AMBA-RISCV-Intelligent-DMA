// dma_defs.svh : kieu du lieu va macro dung chung cua moi truong dma

// ---- tu dma_job.svh ----

typedef enum bit [1:0] { DMA_MEMCPY = 2'd0, DMA_THRESH = 2'd1, DMA_STREAM = 2'd2 } dma_mode_e;
typedef enum bit [1:0] { ERR_NONE = 2'd0, ERR_READ = 2'd1, ERR_WRITE = 2'd2 } dma_err_e;

// ---- tu dma_cov.svh ----

typedef enum int {
    DEV_SRC_W, DEV_SRC_R, DEV_DST_W, DEV_DST_R, DEV_LEN_W, DEV_LEN_R, DEV_OLEN_W, DEV_OLEN_R,
    DEV_CTRL_START, DEV_CTRL_NOSTART, DEV_CODE_0, DEV_CODE_1, DEV_CODE_2, DEV_CODE_3,
    DEV_STATUS_R, DEV_CYC_R, DEV_RO_W, DEV_UNMAPPED_R, DEV_UNMAPPED_W,
    DEV_CFG_BUSY_IGN,      // ghi SRC / DST / LEN / OUT_LEN luc ban -> bo qua
    DEV_START_BUSY_IGN,    // ghi START luc ban -> bo qua
    DEV_NUM
} dma_ev_e;

// ---- tu dma_scoreboard.svh ----

`uvm_analysis_imp_decl(_axil)
`uvm_analysis_imp_decl(_mem)
`uvm_analysis_imp_decl(_sin)
`uvm_analysis_imp_decl(_sout)
`uvm_analysis_imp_decl(_side)
