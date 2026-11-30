(define (problem milestone-v)
    (:domain any-task)

    (:objects
        jam_jar - item
        kitchen_counter - surface
        kitchen_wp - waypoint
    )

    (:init
        (robot-at kitchen_wp)
        (near kitchen_counter kitchen_wp)
        (on jam_jar kitchen_counter)
        (hand-empty)
        (unsearched kitchen_counter)
    )

    (:goal
        (holding jam_jar)
    )
)
