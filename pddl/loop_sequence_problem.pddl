(define (problem loop_sequence_problem)
  (:domain loop_sequence)

  (:objects
    loc1 loc2 loc3 - Location
    robot1 - Robot
  )

  (:init
    ;; start position
    (at robot1 loc1)

    (oneof
        (at robot1 loc1)
        (at robot1 loc2)
        (at robot1 loc3)
    )

    ;; connectivity
    (connected loc1 loc2)
    (connected loc2 loc3)
    (connected loc3 loc1)
  )

  ;; Goal: full loop ending where we started
  ;;(:goal (and
  ;;  (visited loc1)
  ;;  (visited loc2)
  ;;  (visited loc3)
 ;; ))

  (:goal (and
    (success)
    )
  )
)
