/**
 * Byte accounting for engine-owned buffers. Owners report reservations and
 * releases explicitly; there is no global registry, so each world can keep
 * its own statistics object.
 */
export class MemoryStatistics {
  private reserved = 0;
  private peak = 0;
  private allocations = 0;

  /** Bytes currently reserved by registered owners. */
  get reservedBytes(): number {
    return this.reserved;
  }

  /** Largest value {@link reservedBytes} has reached. */
  get peakReservedBytes(): number {
    return this.peak;
  }

  /** Number of buffer allocations recorded, including growth reallocations. */
  get allocationCount(): number {
    return this.allocations;
  }

  recordAllocation(bytes: number): void {
    this.reserved += bytes;
    this.allocations++;
    if (this.reserved > this.peak) this.peak = this.reserved;
  }

  recordRelease(bytes: number): void {
    this.reserved -= bytes;
  }
}
