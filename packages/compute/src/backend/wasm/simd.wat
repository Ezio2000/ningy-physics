(module
 (memory (export "memory") 1)
 (func (export "advance") (param $p i32) (param $v i32) (param $m i32) (param $s i32) (param $n i32) (param $dt f64)
   (local $current v128) (local $step v128) (local $mask v128)
   (local.set $step (f64x2.splat (local.get $dt)))
   (block $tail (loop $pairs
     (br_if $tail (i32.lt_u (local.get $n) (i32.const 2)))
     (local.set $current (v128.load (local.get $p)))
     (local.set $mask (v128.and (f64x2.ne (v128.load (local.get $m)) (v128.const i32x4 0 0 0 0))
                                (f64x2.eq (v128.load (local.get $s)) (v128.const i32x4 0 0 0 0))))
     (v128.store (local.get $p) (v128.bitselect
       (f64x2.add (local.get $current) (f64x2.mul (local.get $step) (v128.load (local.get $v))))
       (local.get $current) (local.get $mask)))
     (local.set $p (i32.add (local.get $p) (i32.const 16)))
     (local.set $v (i32.add (local.get $v) (i32.const 16)))
     (local.set $m (i32.add (local.get $m) (i32.const 16)))
     (local.set $s (i32.add (local.get $s) (i32.const 16)))
     (local.set $n (i32.sub (local.get $n) (i32.const 2)))
     (br $pairs)))
   (if (local.get $n) (then
    (if (i32.and (f64.ne (f64.load (local.get $m)) (f64.const 0))
                 (f64.eq (f64.load (local.get $s)) (f64.const 0)))
     (then (f64.store (local.get $p) (f64.add (f64.load (local.get $p))
                       (f64.mul (local.get $dt) (f64.load (local.get $v)))))))))))
