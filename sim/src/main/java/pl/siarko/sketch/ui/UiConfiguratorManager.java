package pl.siarko.sketch.ui;

import pl.siarko.di.ObjectManager;
import pl.siarko.sketch.ui.configurators.AbstractUiConfigurator;
import pl.siarko.sketch.ui.configurators.ConnectionControls;
import pl.siarko.sketch.ui.configurators.GaitControls;
import pl.siarko.sketch.ui.configurators.MovementControls;

import java.util.ArrayDeque;

public class UiConfiguratorManager {

    ArrayDeque<AbstractUiConfigurator> uiConfigurators = new ArrayDeque<>();

    public UiConfiguratorManager(ObjectManager objectManager){
        this.uiConfigurators.add(objectManager.get(GaitControls.class));
        this.uiConfigurators.add(objectManager.get(ConnectionControls.class));
        this.uiConfigurators.add(objectManager.get(MovementControls.class));
    }

    public void configure() {
        for (AbstractUiConfigurator abstractUiConfigurator : this.uiConfigurators) {
            abstractUiConfigurator.configure();
        }
    }
}
