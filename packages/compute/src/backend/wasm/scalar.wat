(module
 (memory (export "memory") 1)
 ;; Each axis contains contiguous doubles. Zero mobility or nonzero sleep flags pin a row.
 (func (export "advance") (param $p i32) (param $v i32) (param $m i32) (param $s i32) (param $n i32) (param $dt f64)
   (local $i i32)
   (block $done (loop $rows
     (br_if $done (i32.ge_u (local.get $i) (local.get $n)))
     (if (i32.and (f64.ne (f64.load (local.get $m)) (f64.const 0))
                  (f64.eq (f64.load (local.get $s)) (f64.const 0)))
       (then (f64.store (local.get $p) (f64.add (f64.load (local.get $p))
                     (f64.mul (local.get $dt) (f64.load (local.get $v)))))))
     (local.set $p (i32.add (local.get $p) (i32.const 8)))
     (local.set $v (i32.add (local.get $v) (i32.const 8)))
     (local.set $m (i32.add (local.get $m) (i32.const 8)))
     (local.set $s (i32.add (local.get $s) (i32.const 8)))
     (local.set $i (i32.add (local.get $i) (i32.const 1)))
     (br $rows)))))
