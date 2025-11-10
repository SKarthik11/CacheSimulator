#ifndef SIM_CACHE_H
#define SIM_CACHE_H

#include <cstdint>
#include <vector>

typedef struct {
   uint32_t BlockSize;
   uint32_t L1Size;
   uint32_t L1Assoc;
   uint32_t L2Size;
   uint32_t L2Assoc;
   uint32_t PrefetchN;
   uint32_t PrefetchM;
} CacheParameters;  // Renamed from cache_params_t

// Basic cache line
typedef struct {
    bool valid = false;
    bool dirty = false;
    uint32_t tag = 0;
    uint64_t lru = 0;
} CacheLine;  // Renamed from line_t

// Cache statistics
typedef struct {
    uint64_t reads = 0;
    uint64_t writes = 0;
    uint64_t hits = 0;
    uint64_t misses = 0;
    uint64_t evictions = 0;
    uint64_t writebacks = 0;
    uint64_t fills = 0;
} CacheStats;  // Renamed from cache_stats_t

// Main memory statistics
typedef struct {
    uint64_t reads = 0;
    uint64_t writes = 0;
} MemoryStats;  // Renamed from mainmem_stats_t

struct StreamBuffer {
    std::vector<uint32_t> blocks;  // sequential block addresses
    uint64_t last_used = 0;        // for LRU replacement
};

// One cache level (L1, L2, etc.)
typedef struct CacheLevel {
    uint64_t CacheSize = 0;       // Renamed from sizeB
    uint64_t assoc = 0;
    uint64_t BlockSize = 0;       // Renamed from blockB
    uint64_t sets = 0;
    uint64_t idx_bits = 0, off_bits = 0, tag_bits = 0;
    uint64_t idx_mask = 0;
    uint64_t time_ctr = 0;
    uint64_t prefetches = 0;
    uint64_t prefetch_misses = 0;
    uint64_t prefetched_blocks = 0;
    std::vector<StreamBuffer> stream_buffers;

    CacheStats stats;

    // Per-level miss tracking
    uint64_t read_misses = 0;
    uint64_t write_misses = 0;

    std::vector<std::vector<CacheLine>> lines;

    CacheLevel* next = nullptr;     // next level (L2)
    MemoryStats* mm = nullptr;      // main memory
} CacheLevel;  // Renamed from cache_level_t

// Function prototypes
void cache_level_init(CacheLevel& L, uint32_t CacheSize, uint32_t assoc,
                 uint32_t BlockSize, CacheLevel* next, MemoryStats* mm);

void cache_cpu_read(CacheLevel& L1, uint32_t addr, const CacheParameters& p);
void cache_cpu_write(CacheLevel& L1, uint32_t addr, const CacheParameters& p);

#endif
