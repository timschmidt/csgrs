;; Positive controls for the import and memory-growth restrictions in linked clients.
(module
  (import "env" "hook" (func))
  (memory 1)
  (func (export "grow") (result i32)
    (memory.grow (i32.const 1))))
