/* Included by debug_console.c: its command mutex serializes formatting scratch.
 * start/stop affect recording only; no estimator/calibration/actuator writes. */
static void cmd_body_record(int argc,char *argv[]) {
    if(argc!=2)return;
    if(!strcmp(argv[1],"start")) {
        if(!exo_body_record_start()){debug_printf("BODYERROR,1,allocation_or_session_exhausted\r\n");return;}
    } else if(!strcmp(argv[1],"stop"))exo_body_record_stop();
    exo_body_bounds_t b;exo_body_record_bounds(&b);
    if(!strcmp(argv[1],"start")||!strcmp(argv[1],"stop")||!strcmp(argv[1],"status")) {
        const esp_app_desc_t *app=esp_app_get_description();char hash[65];
        for(unsigned i=0;i<32;i++)snprintf(hash+2*i,3,"%02x",app->app_elf_sha256[i]);
        exo_ble_snapshot_t ble={0};(void)exo_ble_get_snapshot(&ble);
        debug_printf("BODYMETA,1,%lu,%s,%s,%lu,%u,%u,%u,%lu,%lu,%lu\r\n",
            (unsigned long)ble.boot_id,app->version,hash,(unsigned long)b.session,
            EXO_BODY_WORDS,EXO_BODY_CAPACITY,b.enabled,(unsigned long)b.oldest,
            (unsigned long)b.latest,(unsigned long)b.overwritten);
        return;
    }
    errno=0;char *end=NULL;unsigned long session=strtoul(argv[1],&end,10);
    if(errno||argv[1][0]=='-'||end==argv[1]||!end||*end!=':'||session>UINT32_MAX)return;
    const char *tail=end+1;errno=0;unsigned long parsed=strtoul(tail,&end,10);
    if(errno||tail[0]=='-'||end==tail||!end||*end||parsed>UINT32_MAX)return;
    if(session!=b.session){debug_printf("BODYERROR,1,session_changed\r\n");return;}
    uint32_t cursor=(uint32_t)parsed;unsigned emitted=0;
    /* Formatting runs in the console task, never on a control/sampler stack. */
    struct {exo_body_packet_t packet;char hex[EXO_BODY_HEX_BYTES];} *scratch=malloc(sizeof(*scratch));
    if(!scratch){debug_printf("BODYERROR,1,format_allocation_failed\r\n");return;}
    exo_body_packet_t *packet=&scratch->packet;char *hex=scratch->hex;
    for(;emitted<24&&exo_body_record_after((uint32_t)session,cursor,b.latest,packet);emitted++) {
        exo_body_record_hex(packet,hex);
        debug_printf("BODY,1,%lu,%lu,%s,%08lx\r\n",(unsigned long)packet->word[1],
            (unsigned long)packet->word[2],hex,(unsigned long)exo_body_record_crc(packet));
        cursor=packet->word[2];
    }
    free(scratch);
    debug_printf("BODYEND,1,%lu,%lu,%lu,%u,%lu\r\n",(unsigned long)b.session,
        (unsigned long)cursor,(unsigned long)b.latest,emitted,(unsigned long)b.overwritten);
}
