/** Each accepted action runs once in order; a failed action does not block later ones. */
export function requestQueue() {
  let tail: Promise<unknown> = Promise.resolve()
  let closed = false
  return {
    enqueue<T>(action: () => Promise<T>): Promise<T> {
      const result = tail.then(() => {
        if (closed) throw Error('调试页面已关闭')
        return action()
      })
      tail = result.catch(() => {})
      return result
    },
    close() { closed = true },
  }
}
