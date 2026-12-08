/** Serialize live slider requests; keep only the newest unsent value per joint. */
export function offsetSender(send: (id: number, offset: number) => Promise<unknown>, pending: (value: boolean) => void, failed: (error: unknown) => void) {
  const waiting = new Map<number, number>()
  let running = false
  let closed = false
  let activeId: number | null = null
  async function drain() {
    if (running || closed) return
    running = true
    pending(true)
    try {
      while (!closed && waiting.size) {
        const [id, offset] = waiting.entries().next().value!
        waiting.delete(id)
        activeId=id
        try { await send(id,offset) }
        catch(error) { waiting.delete(id);if(!closed)failed(error) }
        finally {activeId=null}
        if (waiting.size) await new Promise(resolve => setTimeout(resolve, 50))
      }
    } finally {
      running = false
      if (!closed) pending(false)
    }
  }
  return {
    push(id: number, offset: number) {
      if (closed) return
      waiting.set(id, offset)
      void drain()
    },
    pendingFor(id:number) {return activeId===id||waiting.has(id)},
    cancel(id:number) {waiting.delete(id)},
    close() { closed = true; waiting.clear() },
  }
}
