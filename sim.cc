#include <stdio.h>
#include <stdlib.h>
#include <inttypes.h>
#include <vector>
#include <cmath>
#include <algorithm>
#include "sim.h"

using namespace std;

// Global prefetch parameters for each level
static uint32_t g_l1_pref_n = 0, g_l1_pref_m = 0;
static uint32_t g_l2_pref_n = 0, g_l2_pref_m = 0;

// ---------------- Helpers ----------------
uint32_t log_2(uint32_t x) { 
    uint32_t n = 0; 
    while ((1u << n) != x) ++n; 
    return n; 
}
bool is_pow2(uint32_t x) { return x && ((x & (x - 1)) == 0); }

struct decoded_t { uint32_t tag, idx, block_addr; };

decoded_t decode(const CacheLevel &L, uint32_t addr) {
    uint32_t idx = (addr >> L.off_bits) & L.idx_mask;
    uint32_t tag = addr >> (L.off_bits + L.idx_bits);
    uint32_t blk = addr & ~(L.BlockSize - 1u);
    return {tag, idx, blk};
}

uint32_t block_addr_init(const CacheLevel &L, uint32_t idx, uint32_t tag) {
    return (tag << (L.idx_bits + L.off_bits)) | (idx << L.off_bits);
}

// ---------------- Build ----------------
void cache_level_init(CacheLevel &L, uint32_t CacheSize, uint32_t assoc,
                 uint32_t BlockSize, CacheLevel *next, MemoryStats *mm) {
    L.CacheSize = CacheSize;
    L.assoc = assoc;
    L.BlockSize = BlockSize;
    L.next = next;
    L.mm = mm;
    L.time_ctr = 0;
    L.stats = {};
    L.read_misses = 0;
    L.write_misses = 0;
    L.stream_buffers.clear();

    if (CacheSize == 0) return;
    if (!is_pow2(BlockSize)) { fprintf(stderr, "BLOCKSIZE must be power of two\n"); exit(1); }
    if (CacheSize % BlockSize) { fprintf(stderr, "SIZE %% BLOCKSIZE != 0\n"); exit(1); }

    uint32_t nblocks = CacheSize / BlockSize;
    if (assoc == 0 || nblocks % assoc) { fprintf(stderr, "(SIZE/BLOCKSIZE) %% ASSOC != 0\n"); exit(1); }

    L.sets = nblocks / assoc;
    if (!is_pow2(L.sets)) { fprintf(stderr, "#sets must be power of two\n"); exit(1); }

    L.off_bits = log_2(BlockSize);
    L.idx_bits = log_2(L.sets);
    L.tag_bits = 32 - L.off_bits - L.idx_bits;
    L.idx_mask = (1u << L.idx_bits) - 1u;

    L.lines.assign(L.sets, vector<CacheLine>(assoc));
}

// ---------------- Victim Selection ----------------
static int find_hit(const CacheLevel &L, uint32_t idx, uint32_t tag) {
    const auto &set = L.lines[idx];
    for (int w = 0; w < (int)L.assoc; ++w)
        if (set[w].valid && set[w].tag == tag) return w;
    return -1;
}

static int select_lru(const CacheLevel &L, uint32_t idx) {
    const auto &set = L.lines[idx];
    for (int w = 0; w < (int)L.assoc; ++w)
        if (!set[w].valid) return w;

    int v = 0;
    uint64_t best = set[0].lru;
    for (int w = 1; w < (int)L.assoc; ++w)
        if (set[w].lru < best) { best = set[w].lru; v = w; }
    return v;
}

// Forward declarations
static void access_with_prefetch(CacheLevel &L, uint32_t addr, bool is_write, bool is_prefetch_req, uint32_t pref_n, uint32_t pref_m, bool stats_already_counted);

// ---------------- Lower-level Ops ----------------
static void fetch(CacheLevel &L, uint32_t blk, bool is_demand, bool is_prefetch = false);

static void writeback(CacheLevel &L, uint32_t blk) {
    if (L.next) {
        L.next->stats.writes++;
        auto d = decode(*L.next, blk);
        int w = find_hit(*L.next, d.idx, d.tag);

        if (w >= 0) {
            auto &line = L.next->lines[d.idx][w];
            line.dirty = true;
            line.lru = ++L.next->time_ctr;
            return;
        }

        L.next->write_misses++;
        int v = select_lru(*L.next, d.idx);
        auto &victim = L.next->lines[d.idx][v];

        if (victim.valid && victim.dirty) {
            uint32_t vaddr = block_addr_init(*L.next, d.idx, victim.tag);
            writeback(*L.next, vaddr);
            L.next->stats.writebacks++;
        }

        victim.valid = true;
        victim.dirty = true;
        victim.tag = d.tag;
        victim.lru = ++L.next->time_ctr;

        if (L.next->next == nullptr && L.next->mm) {
            L.next->mm->writes++;
        }

    } else if (L.mm) {
        L.mm->writes++;
    }
}

// ---------------- Lower-level Ops ----------------
static void fetch(CacheLevel &L, uint32_t blk, bool is_demand, bool is_prefetch) {
    if (!is_demand) return;
    if (L.next) {
        // Pass is_prefetch flag only if actual prefetch
        access_with_prefetch(*L.next, blk, false, is_prefetch, g_l2_pref_n, g_l2_pref_m, false);
    } else if (L.mm) {
        L.mm->reads++;
    }
}


// ---------------- Allocate (WBWA) ----------------
static void allocate(CacheLevel &L, uint32_t addr, bool make_dirty) {
    auto d = decode(L, addr);
    int v = select_lru(L, d.idx);
    auto &line = L.lines[d.idx][v];

    if (line.valid) {
        L.stats.evictions++;
        if (line.dirty) {
            L.stats.writebacks++;
            uint32_t vaddr = block_addr_init(L, d.idx, line.tag);
            writeback(L, vaddr);
        }
    }

    fetch(L, d.block_addr, true, false);
    L.stats.fills++;

    line.valid = true;
    line.dirty = make_dirty;
    line.tag = d.tag;
    line.lru = ++L.time_ctr;
}

// ---------------- Stream Buffer Functions ----------------
static int stream_buffer_search(CacheLevel &L, uint32_t blk_addr, int &pos_out) {
    int best_idx = -1;
    int best_pos = -1;
    uint64_t best_time = 0;
    
    for (int i = 0; i < (int)L.stream_buffers.size(); ++i) {
        auto &buf = L.stream_buffers[i];
        for (int j = 0; j < (int)buf.blocks.size(); ++j) {
            if (buf.blocks[j] == blk_addr) {
                if (buf.last_used > best_time) {
                    best_time = buf.last_used;
                    best_idx = i;
                    best_pos = j;
                }
            }
        }
    }
    
    pos_out = best_pos;
    return best_idx;
}

static void stream_buffer_org(CacheLevel &L, int sb_idx, int sb_pos, uint32_t pref_m) {
    auto &buf = L.stream_buffers[sb_idx];
    uint32_t hit_blk = buf.blocks[sb_pos];
    
    vector<uint32_t> remaining;
    for (int i = sb_pos + 1; i < (int)buf.blocks.size(); ++i) {
        remaining.push_back(buf.blocks[i]);
    }
    
    uint32_t tail = (remaining.empty() ? hit_blk : remaining.back());
    
    buf.blocks = remaining;
    while (buf.blocks.size() < pref_m) {
        ++tail;
        buf.blocks.push_back(tail);
        fetch(L, tail << L.off_bits, true, true);
        L.prefetches++;  // <--- PREFETCH COUNT INCREMENTED HERE
    }
    
    buf.last_used = ++L.time_ctr;
}

static void stream_buffer_create(CacheLevel &L, uint32_t blk_addr, uint32_t pref_n, uint32_t pref_m) {
    if (pref_n == 0 || pref_m == 0) return;
    
    if (L.stream_buffers.size() < pref_n)
        L.stream_buffers.resize(pref_n);
    
    int victim = -1;
    uint64_t lru_time = UINT64_MAX;
    for (int i = 0; i < (int)pref_n; ++i) {
        if (L.stream_buffers[i].blocks.empty()) {
            victim = i;
            break;
        }
        if (L.stream_buffers[i].last_used < lru_time) {
            lru_time = L.stream_buffers[i].last_used;
            victim = i;
        }
    }
    
    auto &buf = L.stream_buffers[victim];
    buf.blocks.clear();
    buf.last_used = ++L.time_ctr;
    
    for (uint32_t i = 1; i <= pref_m; ++i) {
        uint32_t prefetch_blk = blk_addr + i;
        buf.blocks.push_back(prefetch_blk);
        fetch(L, prefetch_blk << L.off_bits, true, true);
        L.prefetches++;  // <--- PREFETCH COUNT INCREMENTED HERE
    }
}

static void stream_buffer_push(CacheLevel &L, uint32_t addr, bool make_dirty, 
                                        int sb_idx, int sb_pos, uint32_t pref_m) {
    auto d = decode(L, addr);
    int v = select_lru(L, d.idx);
    auto &line = L.lines[d.idx][v];

    if (line.valid) {
        L.stats.evictions++;
        if (line.dirty) {
            L.stats.writebacks++;
            uint32_t vaddr = block_addr_init(L, d.idx, line.tag);
            writeback(L, vaddr);
        }
    }

    L.stats.fills++;
    line.valid = true;
    line.dirty = make_dirty;
    line.tag = d.tag;
    line.lru = ++L.time_ctr;
    
    stream_buffer_org(L, sb_idx, sb_pos, pref_m);
}

// ---------------- Access with Prefetch Support ----------------
static void access_with_prefetch(CacheLevel &L, uint32_t addr, bool is_write, bool is_prefetch_req,
                                 uint32_t pref_n, uint32_t pref_m, bool stats_already_counted) {
    auto d = decode(L, addr);
    auto &set = L.lines[d.idx];

    // Track stats ONLY for demand requests (not prefetch) and only if not already counted
    if (!is_prefetch_req && !stats_already_counted) {
        if (is_write) L.stats.writes++;
        else L.stats.reads++;
    }

    // Check cache
    int cache_way = find_hit(L, d.idx, d.tag);

    // Check stream buffers for ALL accesses (both demand and prefetch)
    int sb_idx = -1, sb_pos = -1;
    uint32_t blk_addr = addr >> L.off_bits;
    if (pref_n > 0) {
        if (L.stream_buffers.size() < pref_n)
            L.stream_buffers.resize(pref_n);
        sb_idx = stream_buffer_search(L, blk_addr, sb_pos);
    }

    if (cache_way >= 0) {
        // ====== CACHE HIT ======
        if (!is_prefetch_req) {
            L.stats.hits++;
        }
        set[cache_way].lru = ++L.time_ctr;
        if (is_write) set[cache_way].dirty = true;

        // If found in buffer, advance stream window only
        if (sb_idx >= 0 && pref_n > 0) {
            stream_buffer_org(L, sb_idx, sb_pos, pref_m);
        }
    } else {
        // ====== CACHE MISS ======
        if (sb_idx >= 0 && pref_n > 0) {
            // HIT IN STREAM BUFFER
            //  - DO NOT count as miss!
            //  - DO NOT create new stream!
            //  - Just pull in line and advance/refresh the stream buffer
            stream_buffer_push(L, addr, is_write, sb_idx, sb_pos, pref_m);

        } else {
            // MISS IN BOTH CACHE AND BUFFER
            if (is_prefetch_req) {
                // Prefetch miss, only increment prefetch miss counter
                L.prefetch_misses++;
            } else {
                // True demand miss
                L.stats.misses++;
                if (is_write) L.write_misses++;
                else L.read_misses++;
            }

            int v = select_lru(L, d.idx);
            auto &line = L.lines[d.idx][v];

            // Handle eviction if needed
            if (line.valid) {
                L.stats.evictions++;
                if (line.dirty) {
                    L.stats.writebacks++;
                    uint32_t vaddr = block_addr_init(L, d.idx, line.tag);
                    writeback(L, vaddr);
                }
            }

            // Fetch the block from next level or memory
            fetch(L, d.block_addr, true, is_prefetch_req);
            L.stats.fills++;

            // Install the line
            line.valid = true;
            line.dirty = is_write;
            line.tag = d.tag;
            line.lru = ++L.time_ctr;

            // Only demand miss creates a new stream buffer (never prefetch)
            if (pref_n > 0 && !is_prefetch_req) {
                stream_buffer_create(L, blk_addr, pref_n, pref_m);
            }
        }
    }
}


// ---------------- Access (L1 entry point) ----------------
static void access(CacheLevel &L, uint32_t addr, bool is_write) {
    access_with_prefetch(L, addr, is_write, false, g_l1_pref_n, g_l1_pref_m, false);
}

// ---------------- Print Cache Contents ----------------
static void print_cache_contents(const CacheLevel &L, const char *name) {
    printf("===== %s contents =====\n", name);
    for (uint32_t i = 0; i < L.sets; ++i) {
        printf("set %6u:", i);
        vector<CacheLine> sorted = L.lines[i];
        sort(sorted.begin(), sorted.end(), [](const CacheLine &a, const CacheLine &b) { return a.lru > b.lru; });
        for (const auto &line : sorted) {
            if (line.valid) {
                printf("   %05x", line.tag);
                if (line.dirty) printf(" D");
                else printf("  ");
            }
        }
        printf("\n");
    }
    printf("\n");
}

// ---------------- Print Measurements ----------------
static void print_measurements(const CacheLevel &L1, const CacheLevel &L2, const MemoryStats &MM) {
    // Collect stream buffers from both levels with their timestamps
    std::vector<std::pair<uint64_t, std::vector<uint32_t>>> buffers_with_time;
    
    // Collect from L1
    for (auto &sb : L1.stream_buffers) {
        if (!sb.blocks.empty()) {
            buffers_with_time.push_back({sb.last_used, sb.blocks});
        }
    }
    
    // Collect from L2
    for (auto &sb : L2.stream_buffers) {
        if (!sb.blocks.empty()) {
            buffers_with_time.push_back({sb.last_used, sb.blocks});
        }
    }
    
    // Print if we have any buffers
    if (!buffers_with_time.empty()) {
        // Sort by last_used timestamp in descending order (newest first)
        std::sort(buffers_with_time.begin(), buffers_with_time.end(),
                  [](const auto& a, const auto& b) {
                      return a.first > b.first;
                  });
        
        printf("===== Stream Buffer(s) contents =====\n");
        for (auto &entry : buffers_with_time) {
            for (auto blk : entry.second) printf(" %x ", blk);
            printf("\n");
        }
        printf("\n");
    }

    printf("===== Measurements =====\n");
    uint64_t total = L1.stats.reads + L1.stats.writes;
    double miss_rate = (total ? (double)(L1.read_misses + L1.write_misses) / total : 0.0);

    uint64_t L2_reads = (L2.CacheSize ? L2.stats.reads : 0ULL);
    uint64_t L2_read_misses = (L2.CacheSize ? L2.read_misses : 0ULL);
    double L2_miss = (L2_reads ? (double)L2_read_misses / (double)L2_reads : 0.0);

    printf("a. L1 reads:                   %" PRIu64 "\n", L1.stats.reads);
    printf("b. L1 read misses:             %" PRIu64 "\n", L1.read_misses);
    printf("c. L1 writes:                  %" PRIu64 "\n", L1.stats.writes);
    printf("d. L1 write misses:            %" PRIu64 "\n", L1.write_misses);
    printf("e. L1 miss rate:               %.4f\n", miss_rate);
    printf("f. L1 writebacks:              %" PRIu64 "\n", L1.stats.writebacks);
    printf("g. L1 prefetches:              %" PRIu64 "\n", L1.prefetches);
    printf("h. L2 reads (demand):          %" PRIu64 "\n", L2_reads);
    printf("i. L2 read misses (demand):    %" PRIu64 "\n", L2_read_misses);
    printf("j. L2 reads (prefetch):        %" PRIu64 "\n", 0ULL);
    printf("k. L2 read misses (prefetch):  %" PRIu64 "\n", (L2.CacheSize ? L2.prefetch_misses : 0ULL));
    printf("l. L2 writes:                  %" PRIu64 "\n", (L2.CacheSize ? L2.stats.writes : 0ULL));
    printf("m. L2 write misses:            %" PRIu64 "\n", (L2.CacheSize ? L2.write_misses : 0ULL));
    printf("n. L2 miss rate:               %.4f\n", L2_miss);
    printf("o. L2 writebacks:              %" PRIu64 "\n", (L2.CacheSize ? L2.stats.writebacks : 0ULL));
    printf("p. L2 prefetches:              %" PRIu64 "\n", (L2.CacheSize ? L2.prefetches : 0ULL));
    printf("q. memory traffic:             %" PRIu64 "\n", MM.reads + MM.writes);
}

// ---------------- Main ----------------
int main(int argc, char *argv[]) {
    FILE *fp;
    char *trace_file;
    CacheParameters params;  // Renamed from cache_params_t
    char rw;
    uint32_t addr;

    if (argc != 9) {
        printf("Error: Expected 8 command-line arguments but was provided %d.\n", (argc - 1));
        exit(EXIT_FAILURE);
    }

    params.BlockSize = (uint32_t)atoi(argv[1]);
    params.L1Size = (uint32_t)atoi(argv[2]);
    params.L1Assoc = (uint32_t)atoi(argv[3]);
    params.L2Size = (uint32_t)atoi(argv[4]);
    params.L2Assoc = (uint32_t)atoi(argv[5]);
    params.PrefetchN = (uint32_t)atoi(argv[6]);
    params.PrefetchM = (uint32_t)atoi(argv[7]);
    trace_file = argv[8];

    // Set global prefetch parameters based on which level has the prefetch unit
    if (params.L2Size > 0) {
        // L2 exists, so it gets the prefetch unit
        g_l1_pref_n = 0;
        g_l1_pref_m = 0;
        g_l2_pref_n = params.PrefetchN;
        g_l2_pref_m = params.PrefetchM;
    } else {
        // No L2, so L1 gets the prefetch unit
        g_l1_pref_n = params.PrefetchN;
        g_l1_pref_m = params.PrefetchM;
        g_l2_pref_n = 0;
        g_l2_pref_m = 0;
    }

    fp = fopen(trace_file, "r");
    if (!fp) { printf("Error: Unable to open file %s\n", trace_file); exit(EXIT_FAILURE); }

    MemoryStats MM{};  // Renamed from mainmem_stats_t
    CacheLevel L2{};  // Renamed from cache_level_t
    CacheLevel L1{};  // Renamed from cache_level_t

    if (params.L2Size > 0)
        cache_level_init(L2, params.L2Size, params.L2Assoc, params.BlockSize, nullptr, &MM);
    cache_level_init(L1, params.L1Size, params.L1Assoc, params.BlockSize,
                (params.L2Size > 0 ? &L2 : nullptr), &MM);


        printf("===== Simulator configuration =====\n");
    printf("BLOCKSIZE:  %u\n", params.BlockSize);
    printf("L1_SIZE:    %u\n", params.L1Size);
    printf("L1_ASSOC:   %u\n", params.L1Assoc);
    printf("L2_SIZE:    %u\n", params.L2Size);
    printf("L2_ASSOC:   %u\n", params.L2Assoc);
    printf("PREF_N:     %u\n", params.PrefetchN);
    printf("PREF_M:     %u\n", params.PrefetchM);
    printf("trace_file: %s\n\n", trace_file);
    while (fscanf(fp, " %c %x", &rw, &addr) == 2) {
        if (rw == 'r')
            access(L1, addr, false);
        else if (rw == 'w')
            access(L1, addr, true);
        else { printf("Error: Unknown request type %c.\n", rw); fclose(fp); exit(EXIT_FAILURE); }
    }
    fclose(fp);

    print_cache_contents(L1, "L1");
    if (params.L2Size > 0)
        print_cache_contents(L2, "L2");
    print_measurements(L1, L2, MM);

    return 0;
}
