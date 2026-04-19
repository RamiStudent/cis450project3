#include <stdio.h>
#include <stdlib.h>
#include <pthread.h>
#include <unistd.h>
#include <semaphore.h>
#include "common.h" // Common.h is what it includes SPin() and GetTIme()

typedef struct _directions {
    char dir_original;
    char dir_target;
} directions;

typedef struct _car_args {
    int cid;
    float arrival_time;
    directions dir;
} car_args;

// Variables for locks and GLobal
sem_t lane_N, lane_S, lane_E, lane_W;
sem_t quad_NW, quad_NE, quad_SW, quad_SE;
int arrival_order = 0;
pthread_mutex_t order_lock; 
double start_time; // Tracks the relative simulation time

const char* dir_to_str(char d) {
    if(d == '^') return "^";
    if(d == 'v' || d == 'V') return "v";
    if(d == '>') return ">";
    if(d == '<') return "<";
    return "?";
}

void ArriveIntersection(int cid, directions *dir) {
    // Prints the arrival message using relative time
    printf("Time %.1f: Car %d (%s %s), arriving\n", 
           GetTime() - start_time, cid, dir_to_str(dir->dir_original), dir_to_str(dir->dir_target));

    // This is to set it to 2 seconds - 2000000 = 2 seconds
    usleep(2000000); 

    // Wait for the lane to be clear (^ means Northbound so it sits at the south lane)
    if(dir->dir_original == '^') sem_wait(&lane_S);
    else if(dir->dir_original == 'v' || dir->dir_original == 'V') sem_wait(&lane_N);
    else if(dir->dir_original == '>') sem_wait(&lane_W);
    else if(dir->dir_original == '<') sem_wait(&lane_E);

    pthread_mutex_lock(&order_lock);
    arrival_order++; 
    pthread_mutex_unlock(&order_lock);
}

//  Helper to accquire locks in a strict, deadlock proof order
void lock_quadrants(int ne, int nw, int se, int sw) {
    if (ne) sem_wait(&quad_NE);
    if (nw) sem_wait(&quad_NW);
    if (se) sem_wait(&quad_SE);
    if (sw) sem_wait(&quad_SW);
}

// helper to release locks in the exact same order
void unlock_quadrants(int ne, int nw, int se, int sw) {
    if (ne) sem_post(&quad_NE);
    if (nw) sem_post(&quad_NW);
    if (se) sem_post(&quad_SE);
    if (sw) sem_post(&quad_SW);
}

void CrossIntersection(int cid, directions *dir) {
    char orig = dir->dir_original;
    char targ = dir->dir_target;
    int spin_time = 0;

    // Deadlock-proof lock acquisition (Order: NE, NW, SE, SW)
    // Deadlock proof lock acquisition -- Order: NE, NW, SE, SW
    if (orig == '^') {
        if (targ == '>') { lock_quadrants(0, 0, 1, 0); spin_time = 3; } 
        else if (targ == '^') { lock_quadrants(1, 0, 1, 0); spin_time = 4; } 
        else if (targ == '<') { lock_quadrants(1, 1, 1, 0); spin_time = 5; } 
    }
    else if (orig == 'v' || orig == 'V') {
        if (targ == '<') { lock_quadrants(0, 1, 0, 0); spin_time = 3; } 
        else if (targ == 'v' || targ == 'V') { lock_quadrants(0, 1, 0, 1); spin_time = 4; } 
        else if (targ == '>') { lock_quadrants(0, 1, 1, 1); spin_time = 5; } 
    }
    else if (orig == '>') {
        if (targ == 'v' || targ == 'V') { lock_quadrants(0, 0, 0, 1); spin_time = 3; } 
        else if (targ == '>') { lock_quadrants(0, 0, 1, 1); spin_time = 4; } 
        else if (targ == '^') { lock_quadrants(1, 0, 1, 1); spin_time = 5; } 
    }
    else if (orig == '<') {
        if (targ == '^') { lock_quadrants(1, 0, 0, 0); spin_time = 3; } 
        else if (targ == '<') { lock_quadrants(1, 1, 0, 0); spin_time = 4; } 
        else if (targ == 'v' || targ == 'V') { lock_quadrants(1, 1, 0, 1); spin_time = 5; } 
    }

    if (orig == '^') sem_post(&lane_S);
    else if (orig == 'v' || orig == 'V') sem_post(&lane_N);
    else if (orig == '>') sem_post(&lane_W);
    else if (orig == '<') sem_post(&lane_E);

    printf("Time %.1f: Car %d (%s %s),              crossing\n", 
           GetTime() - start_time, cid, dir_to_str(orig), dir_to_str(targ));

    Spin(spin_time);
}

void ExitIntersection(int cid, directions *dir) {
    char orig = dir->dir_original;
    char targ = dir->dir_target;

    printf("Time %.1f: Car %d (%s %s),                      exiting\n", 
           GetTime() - start_time, cid, dir_to_str(orig), dir_to_str(targ));

    // To release locks using the "Helper"
    if (orig == '^') {
        if (targ == '>') { unlock_quadrants(0, 0, 1, 0); } 
        else if (targ == '^') { unlock_quadrants(1, 0, 1, 0); } 
        else if (targ == '<') { unlock_quadrants(1, 1, 1, 0); } 
    }
    else if (orig == 'v' || orig == 'V') {
        if (targ == '<') { unlock_quadrants(0, 1, 0, 0); } 
        else if (targ == 'v' || targ == 'V') { unlock_quadrants(0, 1, 0, 1); } 
        else if (targ == '>') { unlock_quadrants(0, 1, 1, 1); } 
    }
    else if (orig == '>') {
        if (targ == 'v' || targ == 'V') { unlock_quadrants(0, 0, 0, 1); } 
        else if (targ == '>') { unlock_quadrants(0, 0, 1, 1); } 
        else if (targ == '^') { unlock_quadrants(1, 0, 1, 1); } 
    }
    else if (orig == '<') {
        if (targ == '^') { unlock_quadrants(1, 0, 0, 0); } 
        else if (targ == '<') { unlock_quadrants(1, 1, 0, 0); } 
        else if (targ == 'v' || targ == 'V') { unlock_quadrants(1, 1, 0, 1); } 
    }
}

void* Car(void* arg) {
    car_args* args = (car_args*)arg;

    // simulate arrival time
    usleep((int)(args->arrival_time * 1000000));

    ArriveIntersection(args->cid, &args->dir);
    CrossIntersection(args->cid, &args->dir);
    ExitIntersection(args->cid, &args->dir);

    free(args);
    pthread_exit(NULL);
}

int main(int argc, char *argv[]) {
   // records the start time
    start_time = GetTime();

    sem_init(&lane_N, 0, 1);
    sem_init(&lane_S, 0, 1);
    sem_init(&lane_E, 0, 1);
    sem_init(&lane_W, 0, 1);
    sem_init(&quad_NW, 0, 1);
    sem_init(&quad_NE, 0, 1);
    sem_init(&quad_SW, 0, 1);
    sem_init(&quad_SE, 0, 1);
    pthread_mutex_init(&order_lock, NULL);

    pthread_t threads[8];

    float arrival_times[] = {1.1, 2.2, 3.3, 4.4, 5.5, 6.6, 7.7, 8.8};
    char orig_dirs[] = {'^', '^', '^', 'v', 'v', '^', '>', '<'};
    char targ_dirs[] = {'^', '^', '<', 'v', '>', '^', '^', '^'};

    for (int i = 0; i < 8; i++) {
        car_args* args = malloc(sizeof(car_args));
        args->cid = i + 1; 
        args->arrival_time = arrival_times[i];
        args->dir.dir_original = orig_dirs[i];
        args->dir.dir_target = targ_dirs[i];

        pthread_create(&threads[i], NULL, Car, (void*)args);
    }

    for (int i = 0; i < 8; i++) {
        pthread_join(threads[i], NULL);
    }

    return 0;
}