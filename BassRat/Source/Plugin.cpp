#include <juce_audio_utils/juce_audio_utils.h>
#include <juce_dsp/juce_dsp.h>
#include "RatDSP.h"
using APVTS = juce::AudioProcessorValueTreeState;
static const char* kKnobIds[] = {"dist","filter","level","blend","master"};
static const char* kChoiceIds[] = {"op","diode","fet","r16","c13","c15","volt"};
static const char* kChoiceNames[] = {"Op-amp (OP2)","Clipping diodes D2/D3","Transistor T1","R16 (gain)","C13 (low end)","C15 (filter)","Supply"};

static juce::StringArray items(int i){
  juce::StringArray a;
  if(i==0) for(auto& o:kOps) a.add(o.name);
  if(i==1) for(auto& d:kDiodes) a.add(d.name);
  if(i==2) for(auto& f:kFets) a.add(f.name);
  if(i==3) a={"47 ohm","100 ohm","220 ohm (stock)","560 ohm","1k"};
  if(i==4) a={"47u (stock)","10u","4.7u","2.2u","1u"};
  if(i==5) a={"10n (stock)","3.3n","22n","47n"};
  if(i==6) a={"9 V (stock)","12 V","18 V"};
  return a;
}

class Proc : public juce::AudioProcessor {
public:
  Proc() : AudioProcessor(BusesProperties().withInput("In",juce::AudioChannelSet::mono(),true)
             .withOutput("Out",juce::AudioChannelSet::stereo(),true)), state(*this,nullptr,"state",layout()) {}
  static APVTS::ParameterLayout layout(){
    APVTS::ParameterLayout l; const float def[]={.5f,.3f,.85f,.6f,.8f};
    for(int i=0;i<5;++i) l.add(std::make_unique<juce::AudioParameterFloat>(kKnobIds[i],juce::String(kKnobIds[i]),0.0f,1.0f,def[i]));
    for(int i=0;i<7;++i) l.add(std::make_unique<juce::AudioParameterChoice>(kChoiceIds[i],kChoiceNames[i],items(i),i==3?2:0));
    l.add(std::make_unique<juce::AudioParameterBool>("rat","RAT",true));
    l.add(std::make_unique<juce::AudioParameterBool>("on","Pedal On",true));
    for(auto id:{"intrim","outtrim"}) l.add(std::make_unique<juce::AudioParameterFloat>(id,id,-24.0f,24.0f,0.0f));
    return l;
  }
  float v(const char* id) const { return state.getRawParameterValue(id)->load(); }
  void prepareToPlay(double sr,int block) override {
    os.initProcessing((size_t)block); os.reset(); maxBlock=block; rat.prepare(sr*8);
    setLatencySamples(juce::roundToInt(os.getLatencyInSamples()));
    for(int i=0;i<5;++i) cur[i]=v(kKnobIds[i]);
    smooth = 1.0f - std::exp(-1.0f/float(sr*8*0.02));
  }
  void releaseResources() override {}
  bool isBusesLayoutSupported(const BusesLayout& b) const override {
    return b.getMainInputChannels()>=1 && b.getMainInputChannels()<=2 && b.getMainOutputChannels()>=1 && b.getMainOutputChannels()<=2; }
  void processBlock(juce::AudioBuffer<float>& buf, juce::MidiBuffer&) override {
    juce::ScopedNoDenormals nd;
    if(!(v("on")>0.5f)){ for(int c=1;c<buf.getNumChannels();++c) buf.copyFrom(c,0,buf,0,0,buf.getNumSamples()); return; }
    Settings s; s.rat=v("rat")>0.5f;
    int* sel[]={&s.op,&s.diode,&s.fet,&s.r16,&s.c13,&s.c15,&s.volt};
    for(int i=0;i<7;++i) *sel[i]=int(v(kChoiceIds[i]));
    float* knob[]={&s.dist,&s.filter,&s.level,&s.blend,&s.master};
    float tgt[5]; for(int i=0;i<5;++i) tgt[i]=v(kKnobIds[i]);
    const float gin=juce::Decibels::decibelsToGain(v("intrim")), gout=juce::Decibels::decibelsToGain(v("outtrim"));
    juce::dsp::AudioBlock<float> whole(buf); auto mono=whole.getSingleChannelBlock(0);
    for(size_t pos=0; pos<mono.getNumSamples(); pos+=(size_t)maxBlock){
      auto part=mono.getSubBlock(pos, juce::jmin((size_t)maxBlock, mono.getNumSamples()-pos));
      auto up=os.processSamplesUp(part); float* d=up.getChannelPointer(0);
      for(size_t n=0;n<up.getNumSamples();++n){
        for(int i=0;i<5;++i){ cur[i]+=(tgt[i]-cur[i])*smooth; *knob[i]=cur[i]; }
        d[n]=float(rat.run(d[n]*gin,s))*gout;
      }
      os.processSamplesDown(part);
    }
    for(int c=1;c<buf.getNumChannels();++c) buf.copyFrom(c,0,buf,0,0,buf.getNumSamples());
  }
  juce::AudioProcessorEditor* createEditor() override;
  bool hasEditor() const override { return true; }
  const juce::String getName() const override { return "Bass Rat"; }
  bool acceptsMidi() const override { return false; }
  bool producesMidi() const override { return false; }
  double getTailLengthSeconds() const override { return 0.2; }
  int getNumPrograms() override { return 1; }
  int getCurrentProgram() override { return 0; }
  void setCurrentProgram(int) override {}
  const juce::String getProgramName(int) override { return {}; }
  void changeProgramName(int,const juce::String&) override {}
  void getStateInformation(juce::MemoryBlock& m) override { if(auto x=state.copyState().createXml()) copyXmlToBinary(*x,m); }
  void setStateInformation(const void* d,int n) override { if(auto x=getXmlFromBinary(d,n)) state.replaceState(juce::ValueTree::fromXml(*x)); }
  APVTS state;
private:
  juce::dsp::Oversampling<float> os{1,3,juce::dsp::Oversampling<float>::filterHalfBandPolyphaseIIR,true,true};
  Rat rat; float cur[5]{}, smooth=1; int maxBlock=512;
};

static const juce::Colour cream(0xffeadcb5), ink(0xff1d1712), red(0xffa8321e);
struct Retro : juce::LookAndFeel_V4 {
  Retro(){ setColour(juce::Label::textColourId,cream); setColour(juce::ComboBox::backgroundColourId,ink);
    setColour(juce::ComboBox::textColourId,cream); setColour(juce::PopupMenu::backgroundColourId,ink); }
  void drawRotarySlider(juce::Graphics& g,int x,int y,int w,int h,float pos,float a0,float a1,juce::Slider&) override {
    const float r=juce::jmin(w,h)*0.5f-6, cx=x+w*0.5f, cy=y+h*0.5f, a=a0+pos*(a1-a0);
    g.setColour(cream); for(int i=0;i<=10;++i){ const float t=a0+(a1-a0)*i/10.0f;
      g.drawLine(cx+std::sin(t)*(r+1),cy-std::cos(t)*(r+1),cx+std::sin(t)*(r+5),cy-std::cos(t)*(r+5),1.5f); }
    g.setColour(juce::Colours::black); g.fillEllipse(cx-r+2,cy-r+2,2*r-4,2*r-4);
    juce::Path p; p.addTriangle(-r*0.35f,0,r*0.35f,0,0,-r); p.addEllipse(-r*0.55f,-r*0.55f,r*1.1f,r*1.1f);
    g.setColour(juce::Colour(0xff2e2620)); g.fillPath(p,juce::AffineTransform::rotation(a).translated(cx,cy));
    g.setColour(cream); g.drawLine(cx,cy,cx+std::sin(a)*r*0.95f,cy-std::cos(a)*r*0.95f,3.0f);
  }
  void drawToggleButton(juce::Graphics& g,juce::ToggleButton& b,bool,bool) override {
    const float cx=b.getWidth()*0.5f;
    g.setColour(b.getToggleState()?juce::Colour(0xffff4a2a):juce::Colour(0xff43150f)); g.fillEllipse(cx-8,2,16,16);
    g.setColour(juce::Colour(0xffb9b9b4)); g.fillEllipse(cx-24,24,48,48);
    g.setColour(juce::Colour(0xff6f6f6b)); g.fillEllipse(cx-15,33,30,30);
    g.setColour(cream); g.drawText(b.getButtonText(),0,76,b.getWidth(),18,juce::Justification::centred);
  }
};

class ProPanel : public juce::Component {
public:
  explicit ProPanel(Proc& p){
    for(int i=0;i<9;++i){
      label[i].setText(i<7?kChoiceNames[i]:(i==7?"Input trim, dB":"Output trim, dB"),juce::dontSendNotification);
      addAndMakeVisible(label[i]);
    }
    for(int i=0;i<7;++i){ box[i].addItemList(items(i),1); addAndMakeVisible(box[i]);
      boxAtt[i]=std::make_unique<APVTS::ComboBoxAttachment>(p.state,kChoiceIds[i],box[i]); }
    const char* ids[]={"intrim","outtrim"};
    for(int i=0;i<2;++i){ trim[i].setSliderStyle(juce::Slider::LinearHorizontal); addAndMakeVisible(trim[i]);
      trimAtt[i]=std::make_unique<APVTS::SliderAttachment>(p.state,ids[i],trim[i]); }
    setSize(430,360);
  }
  void paint(juce::Graphics& g) override { g.fillAll(juce::Colour(0xff3a2c20)); }
  void resized() override {
    for(int i=0;i<9;++i){ const int y=14+i*37; label[i].setBounds(12,y,170,26);
      if(i<7) box[i].setBounds(190,y,226,26); else trim[i-7].setBounds(190,y,226,26); }
  }
private:
  juce::Label label[9]; juce::ComboBox box[7]; juce::Slider trim[2];
  std::unique_ptr<APVTS::ComboBoxAttachment> boxAtt[7];
  std::unique_ptr<APVTS::SliderAttachment> trimAtt[2];
};

struct ProWindow : juce::DocumentWindow {
  ProWindow(Proc& p, juce::LookAndFeel& lf) : DocumentWindow("BASS RAT - PRO",ink,DocumentWindow::closeButton){
    setLookAndFeel(&lf); setUsingNativeTitleBar(true); setContentOwned(new ProPanel(p),true); setAlwaysOnTop(true); }
  ~ProWindow() override { setLookAndFeel(nullptr); }
  void closeButtonPressed() override { setVisible(false); }
};

class Editor : public juce::AudioProcessorEditor {
public:
  explicit Editor(Proc& p) : AudioProcessorEditor(p), proc(p) {
    setLookAndFeel(&look);
    const char* names[]={"DISTORTION","FILTER","LEVEL","BLEND","MASTER"};
    for(int i=0;i<5;++i){ knob[i].setSliderStyle(juce::Slider::RotaryHorizontalVerticalDrag);
      knob[i].setTextBoxStyle(juce::Slider::NoTextBox,false,0,0); addAndMakeVisible(knob[i]);
      att[i]=std::make_unique<APVTS::SliderAttachment>(p.state,kKnobIds[i],knob[i]);
      label[i].setText(names[i],juce::dontSendNotification); label[i].setJustificationType(juce::Justification::centred);
      addAndMakeVisible(label[i]); }
    ratAtt=std::make_unique<APVTS::ButtonAttachment>(p.state,"rat",ratBtn);
    onAtt=std::make_unique<APVTS::ButtonAttachment>(p.state,"on",onBtn);
    addAndMakeVisible(ratBtn); addAndMakeVisible(onBtn); addAndMakeVisible(pro);
    pro.setColour(juce::TextButton::buttonColourId,red);
    pro.onClick=[this]{ if(!win){ win=std::make_unique<ProWindow>(proc,look); win->centreAroundComponent(this,win->getWidth(),win->getHeight()); }
      win->setVisible(true); win->toFront(true); };
    setSize(520,460);
  }
  ~Editor() override { win.reset(); setLookAndFeel(nullptr); }
  void paint(juce::Graphics& g) override {
    g.fillAll(ink); g.setColour(red); g.fillRoundedRectangle(10,10,500,440,18);
    g.setColour(cream); g.drawRoundedRectangle(18,18,484,424,13,3);
    g.setFont(juce::Font(juce::FontOptions("Times New Roman",54.0f,juce::Font::bold|juce::Font::italic)));
    g.drawText("Bass Rat",0,26,getWidth(),60,juce::Justification::centred);
    g.setFont(juce::Font(juce::FontOptions(13.0f))); g.drawText("THE 7th LINE CIRCUIT",0,82,getWidth(),18,juce::Justification::centred);
  }
  void resized() override {
    const juce::Point<int> at[]={{45,110},{205,110},{365,110},{125,225},{285,225}};
    for(int i=0;i<5;++i){ knob[i].setBounds(at[i].x,at[i].y,110,90); label[i].setBounds(at[i].x,at[i].y+88,110,20); }
    ratBtn.setBounds(90,340,100,96); onBtn.setBounds(330,340,100,96); pro.setBounds(225,375,70,32);
  }
private:
  Proc& proc; Retro look;
  juce::Slider knob[5]; juce::Label label[5];
  juce::ToggleButton ratBtn{"RAT"}, onBtn{"MASTER"}; juce::TextButton pro{"PRO"};
  std::unique_ptr<APVTS::SliderAttachment> att[5];
  std::unique_ptr<APVTS::ButtonAttachment> ratAtt,onAtt;
  std::unique_ptr<ProWindow> win;
};
juce::AudioProcessorEditor* Proc::createEditor(){ return new Editor(*this); }
juce::AudioProcessor* JUCE_CALLTYPE createPluginFilter(){ return new Proc(); }
