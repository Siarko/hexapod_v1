package pl.siarko.sketch.ui;

import pl.siarko.di.ObjectManager;
import pl.siarko.sketch.ui.configurators.AbstractUiConfigurator;
import pl.siarko.sketch.ui.configurators.ConnectionControls;
import pl.siarko.sketch.ui.configurators.GaitControls;
import pl.siarko.sketch.ui.configurators.MovementControls;
import pl.siarko.sketch.ui.configurators.ReplayControls;
import pl.siarko.sketch.ui.configurators.SettingsControls;
import pl.siarko.sketch.ui.configurators.StatsControls;
import pl.siarko.sketch.ui.configurators.LogControls;

import java.util.ArrayDeque;

public class UiConfiguratorManager {

    ArrayDeque<AbstractUiConfigurator> uiConfigurators = new ArrayDeque<>();

    public UiConfiguratorManager(ObjectManager objectManager){
        this.uiConfigurators.add(objectManager.get(GaitControls.class));
        this.uiConfigurators.add(objectManager.get(ConnectionControls.class));
        this.uiConfigurators.add(objectManager.get(MovementControls.class));
        this.uiConfigurators.add(objectManager.get(ReplayControls.class));
        this.uiConfigurators.add(objectManager.get(StatsControls.class));
        this.uiConfigurators.add(objectManager.get(LogControls.class));
        this.uiConfigurators.add(objectManager.get(SettingsControls.class));
    }

    public void configure() {
        for (AbstractUiConfigurator abstractUiConfigurator : this.uiConfigurators) {
            abstractUiConfigurator.configure();
        }
    }
}
