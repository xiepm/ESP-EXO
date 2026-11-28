/** Recovery of an already requested data stream; never motor START/configuration.
 * Count advancing waveform samples, not ACKs, IMU reads or duplicate packets. */
export class TelemetryWatchdog {
  requested=false;
  suppressed=false;
  attempts=0;
  since=0;
  last:number|null=null;
  private stream:number|null=null;
  private sequence:number|null=null;
  private healthySince:number|null=null;
  start(now:number,recovery=false):void {
    this.requested=true;this.suppressed=false;this.since=now;this.last=null;
    this.stream=null;this.sequence=null;this.healthySince=null;
    if(!recovery)this.attempts=0;
  }
  stop():void {this.requested=false;this.suppressed=true;}
  observeStreaming(now:number):void {
    if(!this.requested&&!this.suppressed)this.start(now);
  }
  receive(stream:number,sequence:number,now:number):boolean {
    if(this.stream===stream&&this.sequence!==null) {
      const advance=(sequence-this.sequence)>>>0;
      if(!advance||advance>=0x80000000)return false;
    }
    if(this.last===null||now-this.last>1500)this.healthySince=now;
    this.last=now;this.stream=stream;this.sequence=sequence;
    if(this.healthySince!==null&&now-this.healthySince>=5000)this.attempts=0;
    return true;
  }
  stalled(now:number):boolean {return this.requested&&now-(this.last??this.since)>=3000;}
  claim(now:number):boolean {
    if(!this.stalled(now)||this.attempts>=2)return false;
    this.attempts++;this.since=now;this.last=null;return true;
  }
}
