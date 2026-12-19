/*
 * dtc.c - diagnostic trouble codes stored as a singly linked list
 * Owner: Person A
 *
 * New codes are appended at the tail so they print in the order stored.
 * The same code is never stored twice.
 */
#include "common.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

bool dtc_has(const dtc_node_t *head, const char *code)
{
    for (const dtc_node_t *n = head; n != NULL; n = n->next)
        if (strcmp(n->code, code) == 0)
            return true;
    return false;
}

void dtc_add(dtc_node_t **head, const char *code, uint8_t t)
{
    if (dtc_has(*head, code))
        return;

    dtc_node_t *node = malloc(sizeof *node);
    if (node == NULL) {
        perror("dtc: malloc");
        return;
    }
    snprintf(node->code, sizeof node->code, "%s", code);
    node->t_s  = t;
    node->next = NULL;

    dtc_node_t **pp = head;            /* walk to the tail pointer */
    while (*pp != NULL)
        pp = &(*pp)->next;
    *pp = node;
}

void dtc_print(const dtc_node_t *head)
{
    if (head == NULL) {
        printf("       (no fault codes)\n");
        return;
    }
    for (const dtc_node_t *n = head; n != NULL; n = n->next)
        printf("       %s stored at t=%u s\n", n->code, (unsigned)n->t_s);
}

void dtc_clear(dtc_node_t **head)
{
    dtc_node_t *n = *head;
    while (n != NULL) {
        dtc_node_t *next = n->next;
        free(n);
        n = next;
    }
    *head = NULL;
}
