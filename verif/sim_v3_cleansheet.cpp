// work/sim/sim_v3_cleansheet.cpp
// Silicon-Calibrated Cycle-Accurate Evaluator for Clean-Sheet v3.0 Architectures
// Physical DDR4 MIG latency held constant in nanoseconds (~293.3 ns read, ~253.3 ns write):
//   300 MHz -> r_lat=88, w_lat=76
//   333 MHz -> r_lat=98, w_lat=84
//   350 MHz -> r_lat=103, w_lat=89
#include <cstdint>
#include <cstdio>
#include <cmath>
#include <algorithm>
#include <vector>

struct Arch {
    const char *name;
    int pipes;
    int vmp;              // 8 for v2.x, 1 for v3.0 continuous-stream
    double freq_mhz;
    int burst_max;        // 16 (v2.0) or 64 (v2.1/v3.0 1KB 4KB-safe)
    bool pipe_wb;         // false: 6 cyc/p; true: 2 cyc/p
    bool overlap_i;       // Ping-pong LOAD_I
    bool overlap_wb;      // Shadow output WRITE_OUT overlap
    bool zero_drain;      // Dynamic OPMODE first_j reset -> 0 inter-batch drain
    bool pingpong_jbuf;   // 2 x 32K URAM JBUF Ping-Pong (hides LOAD_J for N > 32K)
    int pipe_depth;       // 35 for v2.x drain, 22 for v3.0 final drain
    int r_lat, w_lat;
};

static uint64_t dma_rd(uint32_t beats, int bmax, int r_lat) {
    uint64_t cyc = 1;
    uint32_t rem = beats;
    while (rem > 0) {
        uint32_t b = std::min(rem, (uint32_t)bmax);
        cyc += 2ULL + (uint64_t)r_lat + (uint64_t)b;
        rem -= b;
    }
    return cyc + 1;
}

static uint64_t dma_wb(uint32_t cnt, int bmax, bool pipe_wb, int w_lat) {
    uint32_t beats = cnt * 2u;
    uint32_t nb = (beats + (uint32_t)bmax - 1u) / (uint32_t)bmax;
    if (!pipe_wb) return 4ULL + (uint64_t)cnt * 6ULL + (uint64_t)nb * ((uint64_t)w_lat + 3ULL);
    return 4ULL + (uint64_t)beats + (uint64_t)nb * ((uint64_t)w_lat + 3ULL);
}

struct Res {
    uint64_t total=0, comp=0, load_j=0, exp_io=0, drain=0;
    double gpps=0, peak=0, util=0;
};

static Res run_sim(const Arch &a, uint32_t N) {
    uint32_t j_blk_cap = a.pingpong_jbuf ? 32768u : 65536u;
    uint32_t j_blocks = (N + j_blk_cap - 1u) / j_blk_cap;
    uint32_t batch_i = (uint32_t)a.pipes * (uint32_t)a.vmp;
    Res r;

    for (uint32_t jb = 0; jb < j_blocks; jb++) {
        uint32_t nj = (jb + 1u == j_blocks) ? (N - jb * j_blk_cap) : j_blk_cap;
        uint64_t lj = dma_rd(nj, a.burst_max, a.r_lat);
        // If pingpong_jbuf, only jb==0 LOAD_J is exposed; subsequent LOAD_J overlaps with previous j_block compute!
        bool j_exposed = (!a.pingpong_jbuf) || (jb == 0);
        if (j_exposed) {
            r.load_j += lj;
            r.total += lj;
        }

        std::vector<uint32_t> batches;
        for (uint32_t off = 0; off < N; off += batch_i)
            batches.push_back(std::min(batch_i, N - off));
        int K = (int)batches.size();

        uint64_t block_io_extra = 0;
        if (a.pingpong_jbuf && jb + 1u < j_blocks) {
            uint32_t nj_next = (jb + 2u == j_blocks) ? (N - (jb + 1u) * j_blk_cap) : j_blk_cap;
            block_io_extra = dma_rd(nj_next, a.burst_max, a.r_lat);
        }

        if (!a.overlap_i && !a.overlap_wb) {
            for (int k = 0; k < K; k++) {
                uint64_t li = dma_rd(batches[k], a.burst_max, a.r_lat);
                uint64_t cp = 3ULL + (uint64_t)a.vmp * nj;
                uint64_t dr = (uint64_t)a.pipe_depth;
                uint64_t wb = dma_wb(batches[k], a.burst_max, a.pipe_wb, a.w_lat);
                r.comp += cp; r.drain += dr; r.exp_io += li + wb;
                r.total += li + cp + dr + wb;
            }
        } else if (a.overlap_i && !a.overlap_wb) {
            uint64_t li0 = dma_rd(batches[0], a.burst_max, a.r_lat);
            r.exp_io += li0; r.total += li0;
            for (int k = 0; k < K; k++) {
                uint64_t cp = 3ULL + (uint64_t)a.vmp * nj;
                uint64_t li_next = (k + 1 < K) ? dma_rd(batches[k+1], a.burst_max, a.r_lat) : 0ULL;
                uint64_t step = std::max(cp, li_next);
                uint64_t dr = (uint64_t)a.pipe_depth;
                uint64_t wb = dma_wb(batches[k], a.burst_max, a.pipe_wb, a.w_lat);
                r.comp += cp; r.drain += dr; r.exp_io += (step - cp) + wb;
                r.total += step + dr + wb;
            }
        } else {
            // Clean-sheet v3.0: Zero-bubble continuous stream + full Shadow Ping-Pong (LOAD_I + WB overlapped)
            uint64_t li0 = dma_rd(batches[0], a.burst_max, a.r_lat);
            r.exp_io += li0; r.total += li0;
            uint64_t block_comp_total = 0;
            uint64_t block_dma_total = 0;
            for (int k = 0; k < K; k++) {
                uint64_t cp = (uint64_t)a.vmp * nj; // zero inter-batch overhead!
                uint64_t dr = a.zero_drain ? 0ULL : (uint64_t)a.pipe_depth;
                uint64_t wb_prev = (k > 0) ? dma_wb(batches[k-1], a.burst_max, a.pipe_wb, a.w_lat) : 0ULL;
                uint64_t li_next = (k + 1 < K) ? dma_rd(batches[k+1], a.burst_max, a.r_lat) : 0ULL;
                // Single DDR4 port: conservatively serialize wb_prev + li_next on DDR4
                uint64_t step = std::max(cp + dr, wb_prev + li_next);
                r.comp += cp; r.drain += dr; r.exp_io += (step - cp - dr);
                r.total += step;
                block_comp_total += step;
                block_dma_total += wb_prev + li_next;
            }
            // Final single drain + final batch writeback
            uint64_t dr_last = a.zero_drain ? (uint64_t)a.pipe_depth : 0ULL;
            uint64_t wb_last = dma_wb(batches[K-1], a.burst_max, a.pipe_wb, a.w_lat);
            r.drain += dr_last; r.exp_io += wb_last;
            r.total += dr_last + wb_last;

            // Check if next J-block LOAD_J exceeded spare DDR4 cycles during this J-block
            if (block_io_extra > 0) {
                uint64_t spare = (block_comp_total > block_dma_total) ? (block_comp_total - block_dma_total) : 0ULL;
                if (block_io_extra > spare) {
                    uint64_t rem_j = block_io_extra - spare;
                    r.load_j += rem_j;
                    r.total += rem_j;
                }
            }
        }
    }
    double sec = (double)r.total / (a.freq_mhz * 1e6);
    r.peak = (double)a.pipes * a.freq_mhz / 1000.0;
    r.gpps = ((double)N * (double)N) / sec / 1e9;
    r.util = 100.0 * r.gpps / r.peak;
    return r;
}

int main() {
    std::vector<Arch> archs = {
        {"v2.0_Base_80p@300M",     80, 8, 300.0, 16, false, false, false, false, false, 35, 88, 76},
        {"v2.1_PlanA_80p@300M",    80, 8, 300.0, 64, true,  true,  false, false, false, 35, 88, 76},
        {"v3.0_Safe_104p@300M",   104, 1, 300.0, 64, true,  true,  true,  true,  true,  22, 88, 76},
        {"v3.0_Opt_112p@300M",    112, 1, 300.0, 64, true,  true,  true,  true,  true,  22, 88, 76},
        {"v3.0_Fast_104p@333M",   104, 1, 333.3, 64, true,  true,  true,  true,  true,  22, 98, 84},
        {"v3.0_Max_120p@300M",    120, 1, 300.0, 64, true,  true,  true,  true,  true,  22, 88, 76},
    };
    uint32_t Ns[] = {1024, 2048, 4096, 8192, 16384, 65536, 262144};
    for (const auto &a : archs) {
        printf("\n=== %s (Peak %.2f Gpps) ===\n", a.name, a.pipes * a.freq_mhz / 1000.0);
        printf("%-8s %12s %9s %8s %10s %10s %10s\n", "N", "TotalCyc", "EffGpps", "Util%", "Comp%", "LoadJ%", "ExpIO%");
        for (uint32_t N : Ns) {
            Res r = run_sim(a, N);
            printf("%-8u %12llu %9.2f %7.2f%% %9.2f%% %9.2f%% %9.2f%%\n",
                   N, (unsigned long long)r.total, r.gpps, r.util,
                   100.0*r.comp/r.total, 100.0*r.load_j/r.total, 100.0*r.exp_io/r.total);
        }
    }
    return 0;
}
