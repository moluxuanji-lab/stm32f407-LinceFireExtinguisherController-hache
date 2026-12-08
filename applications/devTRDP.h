

#ifndef __DEV_TRDP_H
#define __DEV_TRDP_H

/** TRDP process data header - network order and alignment    */
typedef struct
{
    uint32_t  sequenceCounter;                    /**< Unique counter (autom incremented)                     */
    uint16_t  protocolVersion;                    /**< fix value for compatibility (set by the API)           */
    uint16_t  msgType;                            /**< of datagram: PD Request (0x5072) or PD_MSG (0x5064)    */
    uint32_t  comId;                              /**< set by user: unique id                                 */
    uint32_t  etbTopoCnt;                         /**< set by user: ETB to use, '0' for consist local traffic */
    uint32_t  opTrnTopoCnt;                       /**< set by user: direction/side critical, '0' if ignored   */
    uint32_t  datasetLength;                      /**< length of the data to transmit 0...1432                */
    uint32_t  reserved;                           /**< before used for ladder support                         */
    uint32_t  replyComId;                         /**< used in PD request                                     */
    uint32_t  replyIpAddress;                     /**< used for PD request                                    */
    uint32_t  frameCheckSum;                      /**< CRC32 of header                                        */
}trdpHeader_t;

/** Message Types    */
typedef enum{
    TRDP_MSG_PD = 0x5064u,      /**< 'Pd' PD Data                   */
    TRDP_MSG_PP = 0x5070u,      /**< 'Pp' PD Data (Pull Reply)      */
    TRDP_MSG_PR = 0x5072u,      /**< 'Pr' PD Request                */
    TRDP_MSG_PE = 0x5065u,      /**< 'Pe' PD Error                  */
}trdpMSG_e;

typedef void (* trdpDecodeHandler_f)(void*,uint16_t);

void devTrdpInit(trdpDecodeHandler_f trdpDecodeHandler,uint8_t carriageNum);
int8_t devTrdpSend(uint8_t,uint8_t,void* data,uint16_t dataLen);
int8_t devTrdpCheck(void* data,uint16_t dataLen,uint8_t chn);

#endif
