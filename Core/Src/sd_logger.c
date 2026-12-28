#include "sd_logger.h"
#include "sd_disk.h"

_Static_assert(BOAT_LOG_SIZE==OBP_ARCHIVE_PAYLOAD_SIZE,"Log payload size");
_Static_assert(BRIDGE_LOG_RECORD==OBP_ARCHIVE_RECORD_SIZE,"Log record size");
_Static_assert(BRIDGE_LOG_CHUNK==OBP_ARCHIVE_CHUNK_SIZE,"Transfer block size");

void SDLogger_Capture(SDLogger *s,BridgeLog *link,const Autopilot *a,
    const GPS_Data *gps,const OrientationData *imu,const Power_Data *power,uint32_t now) {
    if(s->last_sequence==a->trace.sequence) return;
    if(s->count==SD_LOG_QUEUE || link->status>LOG_RECORDING) {
        s->last_sequence=a->trace.sequence;
        ++link->dropped;
        return;
    }
    SDLogSample *sample=&s->samples[(s->first+s->count)%SD_LOG_QUEUE];
    if(BoatLog_PackNext(sample->payload,&s->last_sequence,a,gps,imu,power,now)) {
        sample->ms=now;
        ++s->count;
    }
}

static void failed(SDLogger *s,BridgeLog *link,int result) {
    ++link->errors;
    link->status=!link->media_id?LOG_UNAVAILABLE:
        result==OBP_ARCHIVE_FULL?LOG_FULL:LOG_WRITE_FAILED;
    link->dropped+=s->count;
    s->count=0;
}
static void read_block(SDLogger *s,BridgeLog *link) {
    obp_archive_chunk_t chunk;
    link->phase=LOG_READING;
    int status=OBP_ARCHIVE_OK;
    /* A download must have an end even while the boat keeps logging. Seal
       the current segment once instead of repeatedly seeking back and
       forth between the writer's tail and the download cursor. */
    if(s->archive.active && link->request_id==s->archive.file_id)
        status=obp_archive_seal(&s->archive);
    if(status==OBP_ARCHIVE_OK)
        status=obp_archive_read(&s->archive,link->request_id,link->request_offset,
                                link->bytes,sizeof(link->bytes),&chunk);
    if(status==OBP_ARCHIVE_OK && !chunk.closed) {
        /* A gap in older segment IDs led straight to the active file. */
        status=obp_archive_seal(&s->archive);
        if(status==OBP_ARCHIVE_OK)
            status=obp_archive_read(&s->archive,link->request_id,link->request_offset,
                                    link->bytes,sizeof(link->bytes),&chunk);
    }
    if(status==OBP_ARCHIVE_BUSY) { link->phase=LOG_REQUESTED; return; }
    if(status==OBP_ARCHIVE_OK) {
        link->file_id=chunk.file_id;
        link->offset=chunk.offset;
        link->size=chunk.size;
        link->length=(uint16_t)chunk.length;
        link->closed=chunk.closed;
        link->result=LOG_DATA;
    } else if(status==OBP_ARCHIVE_END) link->result=LOG_END;
    else {
        link->result=LOG_READ_FAILED;
        if(s->archive.write_error && link->status==LOG_RECORDING)
            failed(s,link,s->archive.write_error);
        else ++link->errors;
    }
    link->phase=LOG_READY;
}
void SDLogger_Process(SDLogger *s,BridgeLog *link,uint32_t now) {
    if(!s->started) {
        s->started=1;
        s->last_sync=now;
        if(f_mount(&s->volume,"0:",1)!=FR_OK) {
            failed(s,link,OBP_ARCHIVE_IO);
            return;
        }
        int status=obp_archive_init(&s->archive,"0:",SD_MediaSeed());
        if(status!=OBP_ARCHIVE_OK) { failed(s,link,status); return; }
        link->media_id=s->archive.media_id;
        link->last_file=s->archive.file_id;
        link->status=LOG_RECORDING;
        return;
    }
    if(link->status==LOG_RECORDING) {
        if(s->count) {
            /* Keep the tail occupied while FatFs services control and new
               samples arrive. A full queue never overwrites this buffer. */
            const SDLogSample *sample=&s->samples[s->first];
            int status=obp_archive_append(&s->archive,OBP_ARCHIVE_TRACE,sample->ms,
                                          sample->payload,sizeof(sample->payload));
            if(status!=OBP_ARCHIVE_OK) { failed(s,link,status); return; }
            s->first=(s->first+1U)%SD_LOG_QUEUE;
            --s->count; ++link->written;
            link->last_file=s->archive.file_id;
            return;
        }
        if((uint32_t)(now-s->last_sync)>=OBP_ARCHIVE_SYNC_MS) {
            s->last_sync=now;
            int status=obp_archive_sync(&s->archive);
            if(status!=OBP_ARCHIVE_OK) failed(s,link,status);
            return;
        }
    }
    if(link->media_id && link->phase==LOG_REQUESTED && (uint32_t)(now-s->read_ms)>=20) {
        s->read_ms=now;
        read_block(s,link);
    }
}
