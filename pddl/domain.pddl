(define (domain mobile_robot_extended)
  (:requirements :typing :negative-preconditions :durative-actions :fluents :conditional-effects)

  (:types
    ;; люди — частный случай цели поиска (found/search); подтипы объявлять до типов без родителя
    person - target
    robot
    location
    object
    target  ; цель для поиска (может быть человеком, другим роботом, докстанцией и т.п.)
  )

  (:predicates
    ;; Базовое положение робота
    (at ?r - robot ?l - location)

    ;; Предикат для отмечания посещённой локации
    (visited ?l - location)

    ;; Локация является частью патрульного маршрута
    (patrol_point ?l - location)

    ;; Предикат для информации о местонахождении человека
    (person_at ?p - person ?l - location)

    ;; Робот следует за человеком
    (following ?r - robot ?p - person)

    ;; Обнаружение цели (человека, другого робота, докстанции и т.п.)
    (found ?r - robot ?t - target)

    ;; Робот ведёт видеонаблюдение
    (video_active ?r - robot)
  )

  (:functions
    (cost)  ; суммарная стоимость выполнения плана (например, время, энергия и т.п.)
  )

  ;; PlanSys2's executor runs durative actions only; durations are nominal (seconds).

  ;; Действие перемещения между локациями
  (:durative-action move
    :parameters (?r - robot ?from - location ?to - location)
    :duration (= ?duration 10)
    :condition (at start (at ?r ?from))
    :effect (and
              (at start (not (at ?r ?from)))
              (at end (at ?r ?to))
              (at end (increase (cost) 1))
            )
  )

  ;; Действие посещения локации (отметить как посещённую)
  (:durative-action visit
    :parameters (?r - robot ?l - location)
    :duration (= ?duration 1)
    :condition (at start (at ?r ?l))
    :effect (at end (visited ?l))
  )

  ;; Действие патрулирования: переход от текущей точки к следующей (зацикленное перемещение)
  (:durative-action patrol_move
    :parameters (?r - robot ?current - location ?next - location)
    :duration (= ?duration 10)
    :condition (and (at start (at ?r ?current)) (at start (patrol_point ?next)))
    :effect (and
              (at start (not (at ?r ?current)))
              (at end (at ?r ?next))
              (at end (increase (cost) 1))
            )
  )

  ;; Действие следования за человеком: робот уходит из текущей локации к человеку
  (:durative-action follow_person
    :parameters (?r - robot ?p - person ?current - location ?target - location)
    :duration (= ?duration 10)
    :condition (and
                 (at start (at ?r ?current))
                 (at start (person_at ?p ?target))
               )
    :effect (and
              (at start (not (at ?r ?current)))
              (at end (following ?r ?p))
              (at end (at ?r ?target))  ; перемещаем робота в локацию, где находится человек
              (at end (increase (cost) 1))
            )
  )

  ;; Действие поиска цели в текущей локации
  (:durative-action search
    :parameters (?r - robot ?l - location ?t - target)
    :duration (= ?duration 5)
    :condition (at start (at ?r ?l))
    :effect (at end (found ?r ?t))
  )

  ;; Действие ожидания (робот остаётся на месте)
  (:durative-action wait
    :parameters (?r - robot ?l - location)
    :duration (= ?duration 5)
    :condition (at start (at ?r ?l))
    :effect (at end (increase (cost) 1))
  )

  ;; Действие ожидания с видеонаблюдением
  (:durative-action wait_and_watch
    :parameters (?r - robot ?l - location)
    :duration (= ?duration 5)
    :condition (at start (at ?r ?l))
    :effect (and
              (at end (video_active ?r))
              (at end (increase (cost) 1))
            )
  )
)
