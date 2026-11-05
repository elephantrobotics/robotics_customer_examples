(define (problem solve-manipulation-sequence)
  (:domain robot-manipulation)
  (:objects
    step1 step2 - step
  )
  (:init
    (cube-on-fixture)
    (not (robot-holding))
    (top-face face_u)
    (bottom-face face_d)
    (front-face face_f)
    (back-face face_b)
    (left-face face_l)
    (right-face face_r)
    (current-step step1)

    (next-step step1 step2)
    (step-type-R-prime step1)
  )
  (:goal (and
    (step-completed step1)
  ))
)