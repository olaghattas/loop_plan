(define (domain loop_sequence)
  (:requirements
    :strips
    :typing
  )
  (:types
    Location
    Robot
  )

  (:predicates
    (at ?r - Robot ?l - Location)
    (connected ?l1 - Location ?l2 - Location)
    (visited ?l - Location) ;; track if a location has been visited in current loop
    (success)
  )


  (:action move
    :parameters (?r - Robot ?from - Location ?to - Location)
    :precondition (and
      (at ?r ?from)
      (connected ?from ?to)
      (not (visited ?to)) ;; ensure we only go to new locations in this loop
    )
    :effect (and
      (not (at ?r ?from))
      (at ?r ?to)
      (visited ?to)
    )
  )


  (:action all_locations_visited
    :parameters ()
    :precondition (and
        (forall (?l - Location)
            (visited ?l)
        )
    )
    :effect (and
        (success)
        (forall (?l - Location)
            (not (visited ?l))
        )
    )
  )
)