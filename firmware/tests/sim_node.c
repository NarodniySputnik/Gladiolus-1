/* Line-oriented node simulator used by tools/test_gl_ground.py (end-to-end test).
 * stdin : "RXHEX <hex>"      feed bytes to the RS-485 receiver
 *         "TIME <unix>"      set clock          "STEP"  mock transmitter tick + gl_node_tick
 *         "FILE <name> <n>"  pre-create file    "STATE" print tx state / tx log
 * stdout: "TXHEX <hex>"      bytes the node wrote to the UART (one line per RXHEX), "OK" otherwise */
#include "mock_hal.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

int main(void)
{
    static mock_t m; static gl_node_t n; char line[8192];
    mock_init(&m);
    memset(&n, 0, sizeof n);
    n.hal = &m.hal; n.key = MOCK_KEY; n.key_len = sizeof MOCK_KEY;
    strcpy(n.sat_call, "GLAD1"); n.my_ssid = GL_SS_OBC2; strcpy(n.gnd_call, "GND1");
    gl_node_init(&n);
    setvbuf(stdout, NULL, _IOLBF, 0);
    while (fgets(line, sizeof line, stdin)) {
        char *s = strtok(line, " \r\n");
        if (!s) continue;
        if (!strcmp(s, "RXHEX")) {
            char *h = strtok(NULL, " \r\n"); m.uart_len = 0;
            for (size_t i = 0; h && h[i] && h[i + 1]; i += 2) { unsigned v; sscanf(h + i, "%2x", &v); gl_node_rx_byte(&n, (uint8_t)v); }
            if (m.uart_len) { printf("TXHEX "); for (size_t i = 0; i < m.uart_len; i++) printf("%02x", m.uart[i]); printf("\n"); }
            else printf("OK\n");
        } else if (!strcmp(s, "TIME")) { m.now = (uint32_t)strtoul(strtok(NULL, " \r\n"), NULL, 10); printf("OK\n"); }
        else if (!strcmp(s, "STEP")) { mock_step(&m); gl_node_tick(&n); printf("OK\n"); }
        else if (!strcmp(s, "FILE")) { char *nm = strtok(NULL, " "); mock_add_file(&m, nm, (uint32_t)atoi(strtok(NULL, " \r\n"))); printf("OK\n"); }
        else if (!strcmp(s, "STATE")) {
            printf("STATE %d log:", n.tx.state);
            for (int i = 0; i < m.tx_log_n; i++) printf(" %s", m.tx_log[i]);
            printf("\n");
        } else printf("ERR\n");
    }
    return 0;
}
