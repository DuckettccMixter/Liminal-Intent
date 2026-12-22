// PulsaretPD.cpp — VCV Rack 2 module wrapping PulsaretPDCore.
//
// Polyphonic: one pulsaret::host::Voice per channel of the V/OCT input (1..16). Each channel
// gets its own output channel; summing is left to the patch (as usual for Rack oscillators),
// so the core's chord bus and limiter are not used.
//
// Voltage conventions (VCV standards):
//   V/OCT             : 1 V per octave, added to the knob
//   FORMANT CV        : 1 V per octave at +100 %, added to the knob
//   DIST, MIX, DUTY CV: 10 V sweeps the full knob travel at +100 %, added to the knob position
//   CV amounts        : bipolar attenuverters, -100..+100 %, default +100 %
//   Formant range     : knob 200..1666 Hz; CV and Track reach 200..4000 Hz
//   SYNC              : one restart per cycle of the sync signal; unpatched = free-running.
//                       Right-click "Classic sync" = 2.1.0 behaviour (any rise through 0 V)
//   TRACK switch      : Fixed = formant knob/CV is an absolute frequency;
//                       Track = it is the formant at C4 (0 V) and moves with the note
//   OUT               : strictly within +-5 V
#include "plugin.hpp"
#include "PulsaretHostVoice.hpp"
#include "PulsaretCurves.hpp"
#include <cmath>

// TEST BUILD ONLY: set to 1 to add a right-click menu that switches the Distortion curve while
// listening. The choice is not saved in patches. Must be 0 in the published version.
#ifndef PULSARET_DIST_AB_MENU
#define PULSARET_DIST_AB_MENU 0
#endif

// Shows and accepts the actual knee value (0.02..0.98) while the knob stores its position (0..1).
struct DistQuantity : ParamQuantity {
	float getDisplayValue() override { return pulsaret::host::distFromKnob(getValue()); }
	void setDisplayValue(float d) override {
		if (std::isfinite(d)) setImmediateValue(pulsaret::host::knobFromDist(d));
	}
};

struct PulsaretPD : Module {
	enum ParamId {
		PITCH_PARAM,
		FORMANT_PARAM,
		DIST_PARAM,
		MIX_PARAM,
		DUTY_PARAM,
		WINDOW_PARAM,
		OVERSAMPLE_PARAM,
		TRACK_PARAM,        // added in 2.1.0; appended so saved patches keep their parameter ids
		FORMANT_CV_PARAM,   // added in 2.2.0; appended for the same reason
		DIST_CV_PARAM,
		MIX_CV_PARAM,
		DUTY_CV_PARAM,
		PARAMS_LEN
	};
	enum InputId {
		VOCT_INPUT,
		FORMANT_INPUT,
		DIST_INPUT,
		MIX_INPUT,
		DUTY_INPUT,
		SYNC_INPUT,
		INPUTS_LEN
	};
	enum OutputId {
		OUT_OUTPUT,
		OUTPUTS_LEN
	};
	enum LightId {
		LIGHTS_LEN
	};

	static constexpr int kMaxChannels = 16;
	static constexpr float kFormantMinHz = 200.f;
	static constexpr float kFormantMaxHz = 4000.f;       // limit for knob + CV (same as the core)
	static constexpr float kFormantKnobMaxHz = 1666.f;   // top of the knob alone
	static constexpr int kKnobLaw = 2;                   // saved in patches; absent = 2.1.0 or older

	pulsaret::host::Voice voices[kMaxChannels];
	float preparedSampleRate = 0.f;
	int windowIndex = -1;
	int oversampleIndex = -1;
	int trackIndex = -1;
	bool classicSync = false;      // 2.1.0 sync; saved in the patch
	bool syncWasPatched = false;
	pulsaret::host::DistCurve distCurve = pulsaret::host::kDistCurve;

	PulsaretPD() {
		config(PARAMS_LEN, INPUTS_LEN, OUTPUTS_LEN, LIGHTS_LEN);
		// Same pitch knob convention as VCV Fundamental VCO: semitones around C4.
		configParam(PITCH_PARAM, -54.f, 54.f, 0.f, "Frequency", " Hz", dsp::FREQ_SEMITONE, dsp::FREQ_C4);
		// Stored as log2(Hz) so the knob is exponential; displayed in Hz.
		configParam(FORMANT_PARAM, std::log2(kFormantMinHz), std::log2(kFormantKnobMaxHz), std::log2(880.f), "Formant", " Hz", 2.f, 1.f);
		// Dist and Duty store the knob position; the curves are in PulsaretCurves.hpp.
		configParam<DistQuantity>(DIST_PARAM, 0.f, 1.f, pulsaret::host::knobFromDist(0.28f), "Phase distortion knee (d)");
		configParam(MIX_PARAM, 0.f, 1.f, 0.35f, "Formant carrier mix", "%", 0.f, 100.f);
		configParam(DUTY_PARAM, 0.f, 1.f, pulsaret::host::knobFromDuty(0.65f), "Pulsaret duty", "%", 10.f, 10.f);   // 10 % * 10^x
		configSwitch(WINDOW_PARAM, 0.f, 2.f, 1.f, "Window", {"Hann", "Blackman-Harris", "Tukey"});
		configSwitch(OVERSAMPLE_PARAM, 0.f, 2.f, 2.f, "Oversampling", {"1x", "2x", "4x"});
		configSwitch(TRACK_PARAM, 0.f, 1.f, 0.f, "Formant", {"Fixed", "Track"});
		configParam(FORMANT_CV_PARAM, -1.f, 1.f, 1.f, "Formant CV amount", "%", 0.f, 100.f);
		configParam(DIST_CV_PARAM, -1.f, 1.f, 1.f, "Phase distortion CV amount", "%", 0.f, 100.f);
		configParam(MIX_CV_PARAM, -1.f, 1.f, 1.f, "Mix CV amount", "%", 0.f, 100.f);
		configParam(DUTY_CV_PARAM, -1.f, 1.f, 1.f, "Duty CV amount", "%", 0.f, 100.f);

		configInput(VOCT_INPUT, "1V/octave pitch");
		configInput(FORMANT_INPUT, "Formant CV (1V/octave at +100%)");
		configInput(DIST_INPUT, "Phase distortion CV");
		configInput(MIX_INPUT, "Mix CV");
		configInput(DUTY_INPUT, "Duty CV");
		configInput(SYNC_INPUT, "Sync");
		configOutput(OUT_OUTPUT, "Audio");
	}

	void prepareVoices(float sampleRate) {
		for (int c = 0; c < kMaxChannels; c++) {
			voices[c].prepare(sampleRate);
			if (windowIndex >= 0) voices[c].setWindow(windowIndex);
			if (oversampleIndex >= 0) voices[c].setOversampling(oversampleIndex);
			if (trackIndex >= 0) voices[c].setFormantTracking(trackIndex == 1, dsp::FREQ_C4);
		}
		preparedSampleRate = sampleRate;
	}

	void onSampleRateChange(const SampleRateChangeEvent& e) override {
		prepareVoices(e.sampleRate);
	}

	void onReset() override {
		classicSync = false;
		if (preparedSampleRate > 0.f) prepareVoices(preparedSampleRate);
	}

	json_t* dataToJson() override {
		json_t* rootJ = json_object();
		json_object_set_new(rootJ, "knobLaw", json_integer(kKnobLaw));
		json_object_set_new(rootJ, "classicSync", json_boolean(classicSync));
		return rootJ;
	}

	void dataFromJson(json_t* rootJ) override {
		json_t* j = json_object_get(rootJ, "classicSync");
		if (j) classicSync = json_boolean_value(j);
	}

	// Patches and presets from 2.1.0 or older stored the Dist and Duty values themselves.
	// Convert them to knob positions so the knobs keep their sound. Rack has already limited
	// the loaded values to the new knob ranges at this point, which only affects Formant
	// settings above 1666 Hz.
	void fromJson(json_t* rootJ) override {
		Module::fromJson(rootJ);
		json_t* paramsJ = json_object_get(rootJ, "params");
		json_t* dataJ = json_object_get(rootJ, "data");
		json_t* lawJ = dataJ ? json_object_get(dataJ, "knobLaw") : NULL;
		if (!paramsJ || (lawJ && json_integer_value(lawJ) >= kKnobLaw)) return;

		classicSync = true;     // keeps the sync sound of old patches

		size_t i;
		json_t* paramJ;
		json_array_foreach(paramsJ, i, paramJ) {
			json_t* idJ = json_object_get(paramJ, "id");
			json_t* valueJ = json_object_get(paramJ, "value");
			if (!idJ || !valueJ) continue;
			const float v = json_number_value(valueJ);
			if (json_integer_value(idJ) == DIST_PARAM)
				getParamQuantity(DIST_PARAM)->setImmediateValue(pulsaret::host::knobFromDist(v));
			else if (json_integer_value(idJ) == DUTY_PARAM)
				getParamQuantity(DUTY_PARAM)->setImmediateValue(pulsaret::host::knobFromDuty(v));
		}
		// An old preset has no CV amounts. Loaded onto an existing module, they would otherwise
		// keep whatever they were set to.
		for (int p : {FORMANT_CV_PARAM, DIST_CV_PARAM, MIX_CV_PARAM, DUTY_CV_PARAM})
			getParamQuantity(p)->setImmediateValue(1.f);
	}

	void process(const ProcessArgs& args) override {
		if (args.sampleRate != preparedSampleRate) prepareVoices(args.sampleRate);

		const int w = (int) std::round(params[WINDOW_PARAM].getValue());
		if (w != windowIndex) {
			windowIndex = w;
			for (int c = 0; c < kMaxChannels; c++) voices[c].setWindow(w);
		}
		const int o = (int) std::round(params[OVERSAMPLE_PARAM].getValue());
		if (o != oversampleIndex) {
			oversampleIndex = o;
			for (int c = 0; c < kMaxChannels; c++) voices[c].setOversampling(o);
		}
		const int t = (int) std::round(params[TRACK_PARAM].getValue());
		if (t != trackIndex) {
			trackIndex = t;
			for (int c = 0; c < kMaxChannels; c++) voices[c].setFormantTracking(t == 1, dsp::FREQ_C4);
		}

		const int channels = std::max(1, inputs[VOCT_INPUT].getChannels());
		const float pitchKnob = params[PITCH_PARAM].getValue() / 12.f;      // octaves from C4
		const float formantKnob = params[FORMANT_PARAM].getValue();         // log2(Hz)
		const float distKnob = params[DIST_PARAM].getValue();
		const float mixKnob = params[MIX_PARAM].getValue();
		const float dutyKnob = params[DUTY_PARAM].getValue();
		const float formantAmt = params[FORMANT_CV_PARAM].getValue();
		const float distAmt = params[DIST_CV_PARAM].getValue() * 0.1f;      // 10 V = full travel
		const float mixAmt = params[MIX_CV_PARAM].getValue() * 0.1f;
		const float dutyAmt = params[DUTY_CV_PARAM].getValue() * 0.1f;

		const bool syncPatched = inputs[SYNC_INPUT].isConnected() && !classicSync;
		if (syncPatched != syncWasPatched) {
			syncWasPatched = syncPatched;
			for (int c = 0; c < kMaxChannels; c++) voices[c].resetSync();
		}

		for (int c = 0; c < channels; c++) {
			const float pitch = pitchKnob + inputs[VOCT_INPUT].getPolyVoltage(c);
			const float f0 = dsp::FREQ_C4 * std::exp2(clamp(pitch, -12.f, 12.f));
			const float formantHz = std::exp2(clamp(formantKnob + inputs[FORMANT_INPUT].getPolyVoltage(c) * formantAmt, 0.f, 15.f));
			const float dist = pulsaret::host::distFromKnob(distKnob + inputs[DIST_INPUT].getPolyVoltage(c) * distAmt, distCurve);
			const float mix = mixKnob + inputs[MIX_INPUT].getPolyVoltage(c) * mixAmt;
			const float duty = pulsaret::host::dutyFromKnob(dutyKnob + inputs[DUTY_INPUT].getPolyVoltage(c) * dutyAmt);
			const float sync = inputs[SYNC_INPUT].getPolyVoltage(c);

			// In Track mode the knob/CV formant is transposed by the note inside the voice, and the
			// core applies the 200..4000 Hz limit after that; Fixed mode limits it here as before.
			const float formantIn = (trackIndex == 1) ? formantHz : clamp(formantHz, kFormantMinHz, kFormantMaxHz);
			const float y = syncPatched
				? voices[c].processSynced(f0, formantIn, dist, mix, duty, sync)
				: voices[c].process(f0, formantIn, dist, mix, duty, sync > 0.f);
			outputs[OUT_OUTPUT].setVoltage(5.f * y, c);
		}
		outputs[OUT_OUTPUT].setChannels(channels);
	}
};

// Text labels are drawn in code with Rack's UI font: Rack's SVG loader does not render
// <text> elements, and this keeps the dev panel editable without a vector editor.
struct PulsaretLabels : widget::Widget {
	struct Label { float xMm, yMm; const char* text; float size; };
	std::vector<Label> labels;

	void draw(const DrawArgs& args) override {
		std::shared_ptr<window::Font> font = APP->window->uiFont;
		if (!font) return;
		nvgFontFaceId(args.vg, font->handle);
		nvgFillColor(args.vg, nvgRGB(0xe6, 0xe9, 0xf2));
		nvgTextAlign(args.vg, NVG_ALIGN_CENTER | NVG_ALIGN_MIDDLE);
		for (const Label& l : labels) {
			nvgFontSize(args.vg, l.size);
			const math::Vec p = mm2px(math::Vec(l.xMm, l.yMm));
			nvgText(args.vg, p.x, p.y, l.text, NULL);
		}
	}
};

struct PulsaretPDWidget : ModuleWidget {
	PulsaretPDWidget(PulsaretPD* module) {
		setModule(module);
		setPanel(createPanel(asset::plugin(pluginInstance, "res/PulsaretPD.svg")));   // 10 HP = 50.8 mm

		addChild(createWidget<ScrewSilver>(Vec(RACK_GRID_WIDTH, 0)));
		addChild(createWidget<ScrewSilver>(Vec(box.size.x - 2 * RACK_GRID_WIDTH, 0)));
		addChild(createWidget<ScrewSilver>(Vec(RACK_GRID_WIDTH, RACK_GRID_HEIGHT - RACK_GRID_WIDTH)));
		addChild(createWidget<ScrewSilver>(Vec(box.size.x - 2 * RACK_GRID_WIDTH, RACK_GRID_HEIGHT - RACK_GRID_WIDTH)));

		const float colL = 14.0f, colR = 36.8f;                       // two-column rows
		const float c1 = 9.4f, c2 = 25.4f, c3 = 41.4f;                // three-column rows
		const float j1 = 8.0f, j2 = 19.6f, j3 = 31.2f, j4 = 42.8f;    // four-column jack rows

		addParam(createParamCentered<RoundBigBlackKnob>(mm2px(Vec(colL, 27.0f)), module, PulsaretPD::PITCH_PARAM));
		addParam(createParamCentered<RoundBigBlackKnob>(mm2px(Vec(colR, 27.0f)), module, PulsaretPD::FORMANT_PARAM));

		addParam(createParamCentered<RoundBlackKnob>(mm2px(Vec(c1, 51.0f)), module, PulsaretPD::DIST_PARAM));
		addParam(createParamCentered<RoundBlackKnob>(mm2px(Vec(c2, 51.0f)), module, PulsaretPD::MIX_PARAM));
		addParam(createParamCentered<RoundBlackKnob>(mm2px(Vec(c3, 51.0f)), module, PulsaretPD::DUTY_PARAM));

		addParam(createParamCentered<CKSSThree>(mm2px(Vec(colL, 72.0f)), module, PulsaretPD::WINDOW_PARAM));
		addParam(createParamCentered<CKSSThree>(mm2px(Vec(colR, 72.0f)), module, PulsaretPD::OVERSAMPLE_PARAM));

		// CV section: each amount knob sits directly above its jack.
		const float yAmt = 87.0f, yCv = 97.0f, yIo = 112.0f;
		addParam(createParamCentered<Trimpot>(mm2px(Vec(j1, yAmt)), module, PulsaretPD::FORMANT_CV_PARAM));
		addParam(createParamCentered<Trimpot>(mm2px(Vec(j2, yAmt)), module, PulsaretPD::DIST_CV_PARAM));
		addParam(createParamCentered<Trimpot>(mm2px(Vec(j3, yAmt)), module, PulsaretPD::MIX_CV_PARAM));
		addParam(createParamCentered<Trimpot>(mm2px(Vec(j4, yAmt)), module, PulsaretPD::DUTY_CV_PARAM));
		addInput(createInputCentered<PJ301MPort>(mm2px(Vec(j1, yCv)), module, PulsaretPD::FORMANT_INPUT));
		addInput(createInputCentered<PJ301MPort>(mm2px(Vec(j2, yCv)), module, PulsaretPD::DIST_INPUT));
		addInput(createInputCentered<PJ301MPort>(mm2px(Vec(j3, yCv)), module, PulsaretPD::MIX_INPUT));
		addInput(createInputCentered<PJ301MPort>(mm2px(Vec(j4, yCv)), module, PulsaretPD::DUTY_INPUT));

		addInput(createInputCentered<PJ301MPort>(mm2px(Vec(j1, yIo)), module, PulsaretPD::VOCT_INPUT));
		addInput(createInputCentered<PJ301MPort>(mm2px(Vec(j2, yIo)), module, PulsaretPD::SYNC_INPUT));
		addParam(createParamCentered<CKSS>(mm2px(Vec(j3, yIo)), module, PulsaretPD::TRACK_PARAM));
		addOutput(createOutputCentered<PJ301MPort>(mm2px(Vec(j4, yIo)), module, PulsaretPD::OUT_OUTPUT));

		PulsaretLabels* text = new PulsaretLabels;
		text->box.size = box.size;
		text->labels = {
			{25.4f, 9.0f, "PULSARET PD", 13.f},
			{colL, 16.5f, "PITCH", 9.f}, {colR, 16.5f, "FORMANT", 9.f},
			{c1, 43.0f, "DIST", 9.f}, {c2, 43.0f, "MIX", 9.f}, {c3, 43.0f, "DUTY", 9.f},
			{colL, 62.5f, "WINDOW", 9.f}, {colR, 62.5f, "OVERSAMPLE", 9.f},
			{colL + 9.5f, 68.6f, "TUK", 7.f}, {colL + 9.5f, 72.0f, "B-H", 7.f}, {colL + 9.5f, 75.4f, "HANN", 7.f},
			{colR + 8.0f, 68.6f, "4x", 7.f}, {colR + 8.0f, 72.0f, "2x", 7.f}, {colR + 8.0f, 75.4f, "1x", 7.f},
			{j1, 81.7f, "FORM", 8.f}, {j2, 81.7f, "DIST", 8.f}, {j3, 81.7f, "MIX", 8.f}, {j4, 81.7f, "DUTY", 8.f},
			{j1, 105.0f, "V/OCT", 8.f}, {j2, 105.0f, "SYNC", 8.f}, {j3, 105.0f, "TRACK", 8.f}, {j4, 105.0f, "OUT", 8.f},
			{25.4f, 122.5f, "LIMINAL INTENT", 8.f},
		};
		addChild(text);
	}

	void appendContextMenu(Menu* menu) override {
		PulsaretPD* module = getModule<PulsaretPD>();
		if (!module) return;
		menu->addChild(new MenuSeparator);
		menu->addChild(createBoolPtrMenuItem("Classic sync (2.1.0)", "", &module->classicSync));
#if PULSARET_DIST_AB_MENU
		menu->addChild(createIndexSubmenuItem("Distortion curve (test)", {"Linear", "Power 1.5"},
			[=]() { return (size_t) module->distCurve; },
			[=](size_t i) { module->distCurve = (pulsaret::host::DistCurve) i; }));
#endif
	}
};

Model* modelPulsaretPD = createModel<PulsaretPD, PulsaretPDWidget>("PulsaretPD");
